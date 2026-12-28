#include "drivers/lsm6dsox.hpp"

#include "FreeRTOS.h"
#include "task.h"

namespace drivers {

namespace {

constexpr uint8_t kWhoAmIValue = 0x6C;

constexpr uint8_t kRegPulsed = 0x0B;    // COUNTER_BDR_REG1: bit 7 dataready_pulsed
constexpr uint8_t kRegInt1Ctrl = 0x0D;
constexpr uint8_t kRegWhoAmI = 0x0F;
constexpr uint8_t kRegCtrl1Xl = 0x10;
constexpr uint8_t kRegCtrl2G = 0x11;
constexpr uint8_t kRegCtrl3C = 0x12;
constexpr uint8_t kRegCtrl9Xl = 0x18;
constexpr uint8_t kRegOutTemp = 0x20;   // OUT_TEMP_L, then OUTX_L_G .. OUTZ_H_A (0x21..0x2D)

constexpr uint8_t kCtrl3SwReset = 0x01;
constexpr uint8_t kCtrl3IfInc = 0x04;
constexpr uint8_t kCtrl3Bdu = 0x40;
constexpr uint8_t kInt1DrdyXl = 0x01;
constexpr uint8_t kDataReadyPulsed = 0x80;
constexpr uint8_t kCtrl9I3cDisable = 0xE2;  // reset value 0xE0 (DEN bits) with I3C_disable

constexpr float kG = 9.80665f;
constexpr float kDegToRad = 3.14159265358979f / 180.0f;

int16_t s16(const uint8_t* b) { return static_cast<int16_t>(b[0] | (b[1] << 8)); }

}  // namespace

const char* Lsm6dsox::to_string(Error e) {
    switch (e) {
        case Error::None: return "ok";
        case Error::Bus: return "I2C error";
        case Error::WrongId: return "wrong WHO_AM_I (expected 0x6C)";
        case Error::Reset: return "software reset did not finish";
    }
    return "?";
}

float Lsm6dsox::rate_hz(Rate r) {
    switch (r) {
        case Rate::Hz104: return 104.0f;
        case Rate::Hz208: return 208.0f;
        case Rate::Hz416: return 416.0f;
        case Rate::Hz833: return 833.0f;
    }
    return 0.0f;
}

Lsm6dsox::Error Lsm6dsox::write_reg(uint8_t reg, uint8_t value) {
    bus_status_ = bsp::i2c::write_regs(cfg_.address, reg, &value, 1);
    return bus_status_ == bsp::i2c::Status::Ok ? Error::None : Error::Bus;
}

Lsm6dsox::Error Lsm6dsox::read_reg(uint8_t reg, uint8_t& value) {
    bus_status_ = bsp::i2c::read_regs(cfg_.address, reg, &value, 1);
    return bus_status_ == bsp::i2c::Status::Ok ? Error::None : Error::Bus;
}

Lsm6dsox::Error Lsm6dsox::init(const Config& cfg) {
    cfg_ = cfg;
    uint8_t v = 0;
    if (read_reg(kRegWhoAmI, v) != Error::None) {
        return Error::Bus;
    }
    if (v != kWhoAmIValue) {
        return Error::WrongId;
    }
    if (write_reg(kRegCtrl3C, kCtrl3SwReset) != Error::None) {
        return Error::Bus;
    }
    bool reset_done = false;
    for (int i = 0; i < 10 && !reset_done; ++i) {  // takes ~50 us
        vTaskDelay(pdMS_TO_TICKS(1));
        if (read_reg(kRegCtrl3C, v) != Error::None) {
            return Error::Bus;
        }
        reset_done = (v & kCtrl3SwReset) == 0;
    }
    if (!reset_done) {
        return Error::Reset;
    }
    // Block data update (an output pair is never half old, half new), auto-increment for bursts.
    // Then data-ready as a 75 us pulse rather than a level: a missed read can never leave INT1
    // stuck high. Ranges and rate last: writing ODR starts the sensors.
    const uint8_t odr = static_cast<uint8_t>(static_cast<uint8_t>(cfg.rate) << 4);
    if (write_reg(kRegCtrl3C, kCtrl3Bdu | kCtrl3IfInc) != Error::None ||
        write_reg(kRegCtrl9Xl, kCtrl9I3cDisable) != Error::None ||
        write_reg(kRegPulsed, kDataReadyPulsed) != Error::None ||
        write_reg(kRegInt1Ctrl, kInt1DrdyXl) != Error::None ||
        write_reg(kRegCtrl1Xl, static_cast<uint8_t>(odr | (static_cast<uint8_t>(cfg.accel_range) << 2))) != Error::None ||
        write_reg(kRegCtrl2G, static_cast<uint8_t>(odr | (static_cast<uint8_t>(cfg.gyro_range) << 2))) != Error::None) {
        return Error::Bus;
    }
    // Datasheet table 2: 0.061 mg/LSB at +-2 g, doubling with each range; 8.75 mdps/LSB at 250 dps.
    static constexpr float kAccelMg[] = {0.061f, 0.488f, 0.122f, 0.244f};  // by FS_XL code
    accel_scale_ = kAccelMg[static_cast<uint8_t>(cfg.accel_range)] * 1e-3f * kG;
    gyro_scale_ = 8.75e-3f * static_cast<float>(1 << static_cast<uint8_t>(cfg.gyro_range)) * kDegToRad;
    return Error::None;
}

Lsm6dsox::Error Lsm6dsox::read(uint32_t t_us, Sample& out) {
    uint8_t b[14];
    bus_status_ = bsp::i2c::read_regs(cfg_.address, kRegOutTemp, b, sizeof b);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        return Error::Bus;
    }
    out.t_us = t_us;
    out.temp_raw = s16(&b[0]);
    out.temp_c = static_cast<float>(out.temp_raw) * kTempScale + kTempOffset;
    for (int i = 0; i < 3; ++i) {
        out.gyro_raw[i] = s16(&b[2 + 2 * i]);
        out.accel_raw[i] = s16(&b[8 + 2 * i]);
        out.gyro_rps[i] = static_cast<float>(out.gyro_raw[i]) * gyro_scale_;
        out.accel_mps2[i] = static_cast<float>(out.accel_raw[i]) * accel_scale_;
    }
    return Error::None;
}

}  // namespace drivers
