// Register-level models of the sensors, for the driver tests. Each holds a register file and the
// behaviour the drivers rely on: bank switching and reset on the ICM-20948, the AK09916 that only
// answers in bypass mode, the BMP388's status and data registers.
#pragma once

#include <array>
#include <cstdint>
#include <cstring>

#include "fake_i2c.hpp"

namespace fake {

class Icm20948 : public Device {
public:
    static constexpr uint8_t kBankSel = 0x7F;
    static constexpr uint8_t kPwrMgmt1 = 0x06;
    static constexpr uint8_t kIntPinCfg = 0x0F;
    static constexpr uint8_t kDataStart = 0x2D;  // ACCEL_XOUT_H

    Icm20948() { power_on(); }

    void read(uint8_t reg, uint8_t* data, std::size_t len) override {
        if (bank_ == 0 && reg == kDataStart) {
            std::memcpy(data, data_.data(), len < data_.size() ? len : data_.size());
            return;
        }
        for (std::size_t i = 0; i < len; ++i) data[i] = regs_[bank_][(reg + i) & 0x7F];
    }
    void write(uint8_t reg, const uint8_t* data, std::size_t len) override {
        for (std::size_t i = 0; i < len; ++i) {
            const uint8_t r = static_cast<uint8_t>(reg + i);
            if (r == kBankSel) {
                bank_ = (data[i] >> 4) & 3;
                regs_[0][kBankSel] = regs_[1][kBankSel] = regs_[2][kBankSel] = regs_[3][kBankSel] = data[i];
                continue;
            }
            if (bank_ == 0 && r == kPwrMgmt1 && (data[i] & 0x80)) {
                ++resets;
                power_on();
                continue;
            }
            regs_[bank_][r & 0x7F] = data[i];
        }
    }

    uint8_t reg(int bank, uint8_t r) const { return regs_[bank][r]; }
    int bank() const { return bank_; }
    bool bypass() const { return (regs_[0][kIntPinCfg] & 0x02) != 0; }
    void set_who_am_i(uint8_t v) { regs_[0][0] = who_ = v; }

    // The 23-byte burst: accel, gyro and temperature big-endian, then the AK09916's ST1, HX..HZ
    // (little-endian, in the AK09916's own axes), TMPS and ST2 as copied by the aux I2C master.
    void set_data(std::array<int16_t, 3> accel, std::array<int16_t, 3> gyro, int16_t temp,
                  std::array<int16_t, 3> mag_ak = {}, uint8_t st1 = 0, uint8_t st2 = 0) {
        auto be = [&](int i, int16_t v) {
            data_[i] = static_cast<uint8_t>(static_cast<uint16_t>(v) >> 8);
            data_[i + 1] = static_cast<uint8_t>(v & 0xFF);
        };
        for (int i = 0; i < 3; ++i) {
            be(2 * i, accel[i]);
            be(6 + 2 * i, gyro[i]);
        }
        be(12, temp);
        data_[14] = st1;
        for (int i = 0; i < 3; ++i) {
            data_[15 + 2 * i] = static_cast<uint8_t>(mag_ak[i] & 0xFF);
            data_[16 + 2 * i] = static_cast<uint8_t>(static_cast<uint16_t>(mag_ak[i]) >> 8);
        }
        data_[21] = 0;
        data_[22] = st2;
    }

    int resets = 0;

private:
    void power_on() {
        for (auto& b : regs_) b.fill(0);
        regs_[0][0] = who_;
        regs_[0][kPwrMgmt1] = 0x41;  // sleep, as after reset
        bank_ = 0;
    }

    std::array<std::array<uint8_t, 128>, 4> regs_{};
    std::array<uint8_t, 23> data_{};
    int bank_ = 0;
    uint8_t who_ = 0xEA;
};

// The AK09916 at 0x0C: on the main bus only while the ICM-20948 is in bypass mode.
class Ak09916 : public Device {
public:
    explicit Ak09916(const Icm20948& icm) : icm_(icm) {
        regs_[0x00] = 0x48;  // WIA1
        regs_[0x01] = 0x09;  // WIA2
    }
    bool present() const override { return icm_.bypass() && !absent; }
    void read(uint8_t reg, uint8_t* data, std::size_t len) override {
        for (std::size_t i = 0; i < len; ++i) data[i] = regs_[(reg + i) & 0xFF];
    }
    void write(uint8_t reg, const uint8_t* data, std::size_t len) override {
        for (std::size_t i = 0; i < len; ++i) regs_[(reg + i) & 0xFF] = data[i];
    }
    uint8_t reg(uint8_t r) const { return regs_[r]; }
    void set_wia2(uint8_t v) { regs_[0x01] = v; }
    bool absent = false;

private:
    const Icm20948& icm_;
    std::array<uint8_t, 256> regs_{};
};

class Bmp388 : public Device {
public:
    static constexpr uint8_t kChipId = 0x00;
    static constexpr uint8_t kErr = 0x02;
    static constexpr uint8_t kStatus = 0x03;
    static constexpr uint8_t kPwrCtrl = 0x1B;
    static constexpr uint8_t kOsr = 0x1C;
    static constexpr uint8_t kOdr = 0x1D;
    static constexpr uint8_t kConfig = 0x1F;
    static constexpr uint8_t kCalib = 0x31;
    static constexpr uint8_t kCmd = 0x7E;

    Bmp388() { regs_[kChipId] = 0x50; }

    void read(uint8_t reg, uint8_t* data, std::size_t len) override {
        for (std::size_t i = 0; i < len; ++i) data[i] = regs_[(reg + i) & 0xFF];
    }
    void write(uint8_t reg, const uint8_t* data, std::size_t len) override {
        for (std::size_t i = 0; i < len; ++i) {
            const uint8_t r = static_cast<uint8_t>(reg + i);
            if (r == kCmd && data[i] == 0xB6) {
                ++resets;
                continue;
            }
            regs_[r] = data[i];
            if (r == kPwrCtrl && reject_config) {
                regs_[kErr] |= 0x04;  // conf_err
            }
        }
    }

    uint8_t reg(uint8_t r) const { return regs_[r]; }
    void set_chip_id(uint8_t v) { regs_[kChipId] = v; }
    void set_calibration(const std::array<uint8_t, 21>& nvm) {
        std::memcpy(&regs_[kCalib], nvm.data(), nvm.size());
    }
    // A finished measurement: raw 24-bit pressure and temperature, DRDY bits set if `ready`.
    void set_measurement(uint32_t press_raw, uint32_t temp_raw, bool ready = true) {
        regs_[kStatus] = ready ? 0x70 : 0x10;  // cmd_rdy | drdy_press | drdy_temp
        for (int i = 0; i < 3; ++i) {
            regs_[0x04 + i] = static_cast<uint8_t>(press_raw >> (8 * i));
            regs_[0x07 + i] = static_cast<uint8_t>(temp_raw >> (8 * i));
        }
    }

    int resets = 0;
    bool reject_config = false;

private:
    std::array<uint8_t, 256> regs_{};
};

// LSM6DSOX: a flat register file; the software reset clears CTRL3_C's reset bit after
// `reset_reads` reads (0 = at once), and the burst from OUT_TEMP_L returns set_data().
class Lsm6dsox : public Device {
public:
    static constexpr uint8_t kWhoAmI = 0x0F;
    static constexpr uint8_t kCtrl3 = 0x12;
    Lsm6dsox() { regs_[kWhoAmI] = 0x6C; }

    void read(uint8_t reg, uint8_t* data, std::size_t len) override {
        if (reg == kCtrl3 && pending_reset_ > 0 && --pending_reset_ == 0) {
            regs_[kCtrl3] &= static_cast<uint8_t>(~0x01);
        }
        for (std::size_t i = 0; i < len; ++i) data[i] = regs_[(reg + i) & 0x7F];
    }
    void write(uint8_t reg, const uint8_t* data, std::size_t len) override {
        for (std::size_t i = 0; i < len; ++i) {
            const uint8_t r = static_cast<uint8_t>((reg + i) & 0x7F);
            regs_[r] = data[i];
            if (r == kCtrl3 && (data[i] & 0x01)) {
                ++resets;
                pending_reset_ = reset_reads;
                if (pending_reset_ == 0) regs_[kCtrl3] = 0x04;  // reset value: IF_INC
            }
        }
    }
    uint8_t reg(uint8_t r) const { return regs_[r]; }
    void set_who_am_i(uint8_t v) { regs_[kWhoAmI] = v; }
    // Little-endian temperature, gyro x..z, accel x..z from 0x20.
    void set_data(int16_t temp, std::array<int16_t, 3> gyro, std::array<int16_t, 3> accel) {
        auto le = [&](uint8_t r, int16_t v) {
            regs_[r] = static_cast<uint8_t>(v & 0xFF);
            regs_[r + 1] = static_cast<uint8_t>(static_cast<uint16_t>(v) >> 8);
        };
        le(0x20, temp);
        for (int i = 0; i < 3; ++i) {
            le(static_cast<uint8_t>(0x22 + 2 * i), gyro[i]);
            le(static_cast<uint8_t>(0x28 + 2 * i), accel[i]);
        }
    }
    int resets = 0;
    int reset_reads = 1;  // the bit reads back set once, then clear

private:
    std::array<uint8_t, 128> regs_{};
    int pending_reset_ = 0;
};

// LIS3MDL: multi-byte reads auto-increment only with bit 7 of the register address set, as on
// the chip. One instance can be attached at both 0x1C and 0x1E; `answer_at` says which address
// it acknowledges (0: both), to model a floating SA1 pin.
class Lis3mdl : public Device {
public:
    static constexpr uint8_t kWhoAmI = 0x0F;
    Lis3mdl() { regs_[kWhoAmI] = 0x3D; }

    void read(uint8_t reg, uint8_t* data, std::size_t len) override {
        const bool inc = (reg & 0x80) != 0;
        const uint8_t r0 = reg & 0x7F;
        for (std::size_t i = 0; i < len; ++i) data[i] = regs_[(inc ? r0 + i : r0) & 0x7F];
    }
    void write(uint8_t reg, const uint8_t* data, std::size_t len) override {
        const bool inc = (reg & 0x80) != 0;
        const uint8_t r0 = reg & 0x7F;
        for (std::size_t i = 0; i < len; ++i) regs_[(inc ? r0 + i : r0) & 0x7F] = data[i];
    }
    uint8_t reg(uint8_t r) const { return regs_[r]; }
    void set_who_am_i(uint8_t v) { regs_[kWhoAmI] = v; }
    // STATUS (ZYXDA, ZYXOR) and the little-endian outputs.
    void set_data(std::array<int16_t, 3> mag, bool ready = true, bool overrun = false) {
        regs_[0x27] = static_cast<uint8_t>((ready ? 0x08 : 0) | (overrun ? 0x80 : 0));
        for (int i = 0; i < 3; ++i) {
            regs_[0x28 + 2 * i] = static_cast<uint8_t>(mag[i] & 0xFF);
            regs_[0x29 + 2 * i] = static_cast<uint8_t>(static_cast<uint16_t>(mag[i]) >> 8);
        }
    }

private:
    std::array<uint8_t, 128> regs_{};
};

// Presents a device at one address only while `enabled` is true (for the floating-SA1 model).
class Gate : public Device {
public:
    explicit Gate(Device& d) : d_(d) {}
    bool present() const override { return enabled; }
    void read(uint8_t reg, uint8_t* data, std::size_t len) override { d_.read(reg, data, len); }
    void write(uint8_t reg, const uint8_t* data, std::size_t len) override { d_.write(reg, data, len); }
    bool enabled = true;

private:
    Device& d_;
};

}  // namespace fake
