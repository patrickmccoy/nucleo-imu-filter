// Register map and sequences: ICM-20948 datasheet DS-000189 rev 1.3, AK09916 datasheet.
//
// Magnetometer timing, as measured on the board: the ICM-20948's auxiliary I2C master polls the
// AK09916 at its own rate (I2C_MST_ODR_CONFIG, 1.1 kHz by default), not at the accel/gyro rate.
// At 1.1 kHz most of its snapshots, including the ones carrying DRDY, are overwritten before we
// read them. So the poll rate is set to 137.5 Hz: above the AK09916's 100 Hz, below our read
// rate, so every snapshot is seen. We may see a snapshot twice; a measurement therefore counts as
// new only when DRDY is set and the values differ from the last ones delivered.
#include "drivers/icm20948.hpp"

#include "FreeRTOS.h"
#include "task.h"

namespace drivers {

namespace {

// Bank 0
constexpr uint8_t kWhoAmI = 0x00;
constexpr uint8_t kUserCtrl = 0x03;
constexpr uint8_t kPwrMgmt1 = 0x06;
constexpr uint8_t kPwrMgmt2 = 0x07;
constexpr uint8_t kIntPinCfg = 0x0F;
constexpr uint8_t kIntEnable1 = 0x11;
constexpr uint8_t kAccelXoutH = 0x2D;  // accel(6) gyro(6) temp(2) EXT_SLV_SENS_DATA_00..
constexpr uint8_t kRegBankSel = 0x7F;
// Bank 2
constexpr uint8_t kGyroSmplrtDiv = 0x00;
constexpr uint8_t kGyroConfig1 = 0x01;
constexpr uint8_t kOdrAlignEn = 0x09;
constexpr uint8_t kAccelSmplrtDiv1 = 0x10;
constexpr uint8_t kAccelSmplrtDiv2 = 0x11;
constexpr uint8_t kAccelConfig = 0x14;
// Bank 3
constexpr uint8_t kI2cMstOdrConfig = 0x00;
constexpr uint8_t kI2cMstCtrl = 0x01;
constexpr uint8_t kI2cSlv0Addr = 0x03;
constexpr uint8_t kI2cSlv0Reg = 0x04;
constexpr uint8_t kI2cSlv0Ctrl = 0x05;

constexpr uint8_t kWhoAmIValue = 0xEA;
constexpr uint8_t kUserCtrlI2cMstEn = 1U << 5;
constexpr uint8_t kPwrMgmt1Reset = 1U << 7;
constexpr uint8_t kPwrMgmt1ClkAuto = 0x01;
constexpr uint8_t kIntPinCfgBypassEn = 1U << 1;
constexpr uint8_t kRawData0RdyEn = 1U << 0;

// AK09916, at 0x0C behind the ICM-20948
constexpr uint8_t kAkAddress = 0x0C;
constexpr uint8_t kAkWia2 = 0x01;
constexpr uint8_t kAkSt1 = 0x10;  // ST1, HXL..HZH, TMPS, ST2: 9 bytes
constexpr uint8_t kAkCntl2 = 0x31;
constexpr uint8_t kAkCntl3 = 0x32;
constexpr uint8_t kAkWia2Value = 0x09;
constexpr uint8_t kAkContinuous100Hz = 0x08;
constexpr uint8_t kAkSoftReset = 0x01;
constexpr uint8_t kAkSt1Drdy = 1U << 0;
constexpr uint8_t kAkSt2Hofl = 1U << 3;
// Bits the AK09916 reads as 0 (checked on this chip): ST1 has only DRDY and DOR. In ST2, bits
// 4-6 change from sample to sample, so only bits 0-2 are checked.
constexpr uint8_t kAkSt1Reserved = 0xFC;
constexpr uint8_t kAkSt2Reserved = 0x07;

constexpr std::size_t kBurstLen = 14 + 9;

constexpr float kGravity = 9.80665f;
constexpr float kDegToRad = 3.14159265358979f / 180.0f;

int16_t be16(const uint8_t* p) { return static_cast<int16_t>((p[0] << 8) | p[1]); }
int16_t le16(const uint8_t* p) { return static_cast<int16_t>((p[1] << 8) | p[0]); }

void sleep_ms(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms) + 1); }

}  // namespace

const char* Icm20948::to_string(Error e) {
    switch (e) {
        case Error::None: return "ok";
        case Error::Bus: return "I2C transfer failed";
        case Error::WrongId: return "WHO_AM_I mismatch (not an ICM-20948?)";
        case Error::MagNotFound: return "AK09916 magnetometer not found";
        case Error::MagWrongId: return "AK09916 WIA2 mismatch";
        case Error::BadConfig: return "rate_divider must be 0..7";
        case Error::BadData: return "corrupt sample (magnetometer status bits)";
    }
    return "?";
}

Icm20948::Error Icm20948::select_bank(uint8_t bank) {
    if (bank == bank_) {
        return Error::None;
    }
    const uint8_t value = static_cast<uint8_t>(bank << 4);
    bus_status_ = bsp::i2c::write_regs(cfg_.address, kRegBankSel, &value, 1);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        bank_ = 0xFF;
        return Error::Bus;
    }
    bank_ = bank;
    return Error::None;
}

Icm20948::Error Icm20948::write_reg(uint8_t bank, uint8_t reg, uint8_t value) {
    if (Error e = select_bank(bank); e != Error::None) {
        return e;
    }
    bus_status_ = bsp::i2c::write_regs(cfg_.address, reg, &value, 1);
    return bus_status_ == bsp::i2c::Status::Ok ? Error::None : Error::Bus;
}

Icm20948::Error Icm20948::read_reg(uint8_t bank, uint8_t reg, uint8_t& value) {
    if (Error e = select_bank(bank); e != Error::None) {
        return e;
    }
    bus_status_ = bsp::i2c::read_regs(cfg_.address, reg, &value, 1);
    return bus_status_ == bsp::i2c::Status::Ok ? Error::None : Error::Bus;
}

#define TRY(expr)                          \
    do {                                   \
        if (Error e_ = (expr); e_ != Error::None) { \
            return e_;                     \
        }                                  \
    } while (0)

Icm20948::Error Icm20948::init(const Config& cfg) {
    if (cfg.rate_divider > 7) {
        return Error::BadConfig;
    }
    cfg_ = cfg;
    bank_ = 0xFF;
    last_mag_raw_ = {};

    uint8_t id = 0;
    TRY(read_reg(0, kWhoAmI, id));
    if (id != kWhoAmIValue) {
        return Error::WrongId;
    }

    // Reset puts every register, including REG_BANK_SEL, back to its default.
    TRY(write_reg(0, kPwrMgmt1, kPwrMgmt1Reset));
    bank_ = 0;
    sleep_ms(100);
    TRY(write_reg(0, kPwrMgmt1, kPwrMgmt1ClkAuto));  // wake, best available clock
    sleep_ms(40);                                     // gyro start-up
    TRY(write_reg(0, kPwrMgmt2, 0x00));               // accel and gyro on, all axes

    // Gyro: rate divider, DLPF on (FCHOICE = 1), range.
    TRY(write_reg(2, kGyroSmplrtDiv, cfg_.rate_divider));
    TRY(write_reg(2, kGyroConfig1, static_cast<uint8_t>(((cfg_.gyro_dlpf & 7U) << 3) |
                                                       (static_cast<uint8_t>(cfg_.gyro_range) << 1) | 1U)));
    // Accel: same output rate (12-bit divider split over two registers), DLPF on, range.
    TRY(write_reg(2, kAccelSmplrtDiv1, 0));
    TRY(write_reg(2, kAccelSmplrtDiv2, cfg_.rate_divider));
    TRY(write_reg(2, kAccelConfig, static_cast<uint8_t>(((cfg_.accel_dlpf & 7U) << 3) |
                                                       (static_cast<uint8_t>(cfg_.accel_range) << 1) | 1U)));
    TRY(write_reg(2, kOdrAlignEn, 0x01));  // accel and gyro sample on the same clock edge

    accel_scale_ = kGravity / static_cast<float>(16384 >> static_cast<uint8_t>(cfg_.accel_range));
    gyro_scale_ = kDegToRad * (250.0f * static_cast<float>(1U << static_cast<uint8_t>(cfg_.gyro_range))) / 32768.0f;

    TRY(setup_magnetometer());

    // INT pin: active high, push-pull, 50 us pulse per sample; raw-data-ready only.
    TRY(write_reg(0, kIntPinCfg, 0x00));
    TRY(write_reg(0, kIntEnable1, kRawData0RdyEn));
    return select_bank(0);
}

Icm20948::Error Icm20948::setup_magnetometer() {
    // Bypass mode connects the AK09916 straight to our I2C bus, so it can be set up directly.
    TRY(write_reg(0, kUserCtrl, 0x00));
    TRY(write_reg(0, kIntPinCfg, kIntPinCfgBypassEn));
    sleep_ms(1);
    // If our MCU was reset while the ICM-20948's I2C master was mid-read, the AK09916 can
    // still be holding SDA low; in bypass mode that is our bus. Clock it free.
    bus_status_ = bsp::i2c::recover();
    if (bus_status_ != bsp::i2c::Status::Ok) {
        return Error::Bus;
    }

    if (!bsp::i2c::probe(kAkAddress)) {
        return Error::MagNotFound;
    }
    uint8_t wia2 = 0;
    bus_status_ = bsp::i2c::read_regs(kAkAddress, kAkWia2, &wia2, 1);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        return Error::Bus;
    }
    if (wia2 != kAkWia2Value) {
        return Error::MagWrongId;
    }
    const uint8_t reset = kAkSoftReset;
    bus_status_ = bsp::i2c::write_regs(kAkAddress, kAkCntl3, &reset, 1);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        return Error::Bus;
    }
    sleep_ms(2);
    const uint8_t mode = kAkContinuous100Hz;
    bus_status_ = bsp::i2c::write_regs(kAkAddress, kAkCntl2, &mode, 1);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        return Error::Bus;
    }

    // Leave bypass; let the ICM-20948's I2C master read ST1..ST2 (9 bytes) into
    // EXT_SLV_SENS_DATA_00..08 at every sample, right after the temperature registers.
    TRY(write_reg(0, kIntPinCfg, 0x00));
    TRY(write_reg(3, kI2cMstOdrConfig, 3));  // poll the AK09916 at 1.1 kHz / 2^3 = 137.5 Hz
    TRY(write_reg(3, kI2cMstCtrl, 0x17));    // stop between reads, 345.6 kHz aux clock
    TRY(write_reg(3, kI2cSlv0Addr, static_cast<uint8_t>(0x80 | kAkAddress)));  // read
    TRY(write_reg(3, kI2cSlv0Reg, kAkSt1));
    TRY(write_reg(3, kI2cSlv0Ctrl, static_cast<uint8_t>(0x80 | 9)));          // enable, 9 bytes
    TRY(write_reg(0, kUserCtrl, kUserCtrlI2cMstEn));
    sleep_ms(20);  // first magnetometer measurement
    return Error::None;
}

#undef TRY

Icm20948::Error Icm20948::read(uint32_t t_us, Sample& out) {
    if (Error e = select_bank(0); e != Error::None) {
        return e;
    }
    uint8_t buf[kBurstLen];
    bus_status_ = bsp::i2c::read_regs(cfg_.address, kAccelXoutH, buf, kBurstLen);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        return Error::Bus;
    }

    const uint8_t* mag = &buf[14];
    if ((mag[0] & kAkSt1Reserved) != 0 || (mag[8] & kAkSt2Reserved) != 0) {
        return Error::BadData;
    }

    out.t_us = t_us;
    for (int i = 0; i < 3; ++i) {
        out.accel_raw[i] = be16(&buf[2 * i]);
        out.gyro_raw[i] = be16(&buf[6 + 2 * i]);
        out.accel_mps2[i] = static_cast<float>(out.accel_raw[i]) * accel_scale_;
        out.gyro_rps[i] = static_cast<float>(out.gyro_raw[i]) * gyro_scale_;
    }
    out.temp_raw = be16(&buf[12]);
    out.temp_c = static_cast<float>(out.temp_raw) * kTempScale + kTempOffset;

    const std::array<int16_t, 3> raw{le16(&mag[1]), le16(&mag[3]), le16(&mag[5])};
    out.mag_new = (mag[0] & kAkSt1Drdy) != 0 && raw != last_mag_raw_;
    out.mag_overflow = (mag[8] & kAkSt2Hofl) != 0;
    if (out.mag_new) {
        last_mag_raw_ = raw;
        // AK09916 axes -> ICM-20948 accel/gyro axes: x stays, y and z flip. The AK09916 range is
        // +-32752, so negating cannot overflow.
        out.mag_raw = {raw[0], static_cast<int16_t>(-raw[1]), static_cast<int16_t>(-raw[2])};
        for (int i = 0; i < 3; ++i) {
            out.mag_uT[i] = static_cast<float>(out.mag_raw[i]) * kMagScale;
        }
    }
    return Error::None;
}

}  // namespace drivers
