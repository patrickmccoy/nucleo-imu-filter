#include "drivers/bmp388.hpp"

#include <initializer_list>

#include "FreeRTOS.h"
#include "task.h"

namespace drivers {

namespace {

constexpr uint8_t kChipId = 0x50;

constexpr uint8_t kRegChipId = 0x00;
constexpr uint8_t kRegErr = 0x02;
constexpr uint8_t kRegStatus = 0x03;   // followed by DATA_0..DATA_5 (0x04..0x09)
constexpr uint8_t kRegPwrCtrl = 0x1B;
constexpr uint8_t kRegOsr = 0x1C;
constexpr uint8_t kRegOdr = 0x1D;
constexpr uint8_t kRegConfig = 0x1F;
constexpr uint8_t kRegCalib = 0x31;    // 21 bytes, NVM_PAR_T1..NVM_PAR_P11
constexpr uint8_t kRegCmd = 0x7E;

constexpr uint8_t kCmdSoftReset = 0xB6;
constexpr uint8_t kErrConf = 1U << 2;
constexpr uint8_t kStatusDrdyPress = 1U << 5;

// PWR_CTRL: pressure and temperature on, normal mode.
constexpr uint8_t kPwrNormal = (1U << 0) | (1U << 1) | (3U << 4);
// OSR: pressure x8 (3), temperature x1 (0). About 19 ms per measurement, under the 20 ms ODR.
constexpr uint8_t kOsr = (3U << 0) | (0U << 3);
constexpr uint8_t kOdr50Hz = 0x02;     // 200 Hz / 2^2
constexpr uint8_t kConfigIirOff = 0x00;

uint16_t u16(const uint8_t* b) { return static_cast<uint16_t>(b[0] | (b[1] << 8)); }
int16_t s16(const uint8_t* b) { return static_cast<int16_t>(u16(b)); }
int8_t s8(uint8_t b) { return static_cast<int8_t>(b); }
uint32_t u24(const uint8_t* b) { return static_cast<uint32_t>(b[0] | (b[1] << 8) | (b[2] << 16)); }

constexpr double pow2(int e) {
    double r = 1.0;
    for (int i = 0; i < (e < 0 ? -e : e); ++i) {
        r *= 2.0;
    }
    return e < 0 ? 1.0 / r : r;
}

}  // namespace

const char* Bmp388::to_string(Error e) {
    switch (e) {
        case Error::None: return "ok";
        case Error::Bus: return "I2C error";
        case Error::NotFound: return "no BMP388 at 0x77 or 0x76";
        case Error::WrongId: return "wrong CHIP_ID";
        case Error::Config: return "configuration rejected";
    }
    return "?";
}

Bmp388::Error Bmp388::write_reg(uint8_t reg, uint8_t value) {
    bus_status_ = bsp::i2c::write_regs(addr_, reg, &value, 1);
    return bus_status_ == bsp::i2c::Status::Ok ? Error::None : Error::Bus;
}

Bmp388::Error Bmp388::read_calibration() {
    uint8_t b[21];
    bus_status_ = bsp::i2c::read_regs(addr_, kRegCalib, b, sizeof b);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        return Error::Bus;
    }
    t1_ = u16(&b[0]) / pow2(-8);
    t2_ = u16(&b[2]) / pow2(30);
    t3_ = s8(b[4]) / pow2(48);
    p1_ = (s16(&b[5]) - pow2(14)) / pow2(20);
    p2_ = (s16(&b[7]) - pow2(14)) / pow2(29);
    p3_ = s8(b[9]) / pow2(32);
    p4_ = s8(b[10]) / pow2(37);
    p5_ = u16(&b[11]) / pow2(-3);
    p6_ = u16(&b[13]) / pow2(6);
    p7_ = s8(b[15]) / pow2(8);
    p8_ = s8(b[16]) / pow2(15);
    p9_ = s16(&b[17]) / pow2(48);
    p10_ = s8(b[19]) / pow2(48);
    p11_ = s8(b[20]) / pow2(65);
    return Error::None;
}

Bmp388::Error Bmp388::init() {
    addr_ = 0;
    for (const uint8_t a : {uint8_t{0x77}, uint8_t{0x76}}) {
        if (bsp::i2c::probe(a)) {
            addr_ = a;
            break;
        }
    }
    if (addr_ == 0) {
        return error_ = Error::NotFound;
    }
    uint8_t id = 0;
    bus_status_ = bsp::i2c::read_regs(addr_, kRegChipId, &id, 1);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        return error_ = Error::Bus;
    }
    if (id != kChipId) {
        return error_ = Error::WrongId;
    }
    if (write_reg(kRegCmd, kCmdSoftReset) != Error::None) {
        return error_ = Error::Bus;
    }
    vTaskDelay(pdMS_TO_TICKS(10));  // reset takes 2 ms
    if (read_calibration() != Error::None) {
        return error_ = Error::Bus;
    }
    // OSR, ODR and filter first: the chip checks them when normal mode is entered.
    if (write_reg(kRegOsr, kOsr) != Error::None || write_reg(kRegOdr, kOdr50Hz) != Error::None ||
        write_reg(kRegConfig, kConfigIirOff) != Error::None || write_reg(kRegPwrCtrl, kPwrNormal) != Error::None) {
        return error_ = Error::Bus;
    }
    uint8_t err = 0;
    bus_status_ = bsp::i2c::read_regs(addr_, kRegErr, &err, 1);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        return error_ = Error::Bus;
    }
    if (err & kErrConf) {
        return error_ = Error::Config;
    }
    return error_ = Error::None;
}

// Datasheet 9.1 (floating point). Double precision: the pressure polynomial adds terms of very
// different size, and at 50 Hz the software doubles cost a few microseconds a second.
double Bmp388::compensate_temp(uint32_t raw) {
    const double d1 = static_cast<double>(raw) - t1_;
    const double d2 = d1 * t2_;
    return d2 + d1 * d1 * t3_;
}

double Bmp388::compensate_pressure(uint32_t raw, double t) const {
    const double up = static_cast<double>(raw);
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double out1 = p5_ + p6_ * t + p7_ * t2 + p8_ * t3;
    const double out2 = up * (p1_ + p2_ * t + p3_ * t2 + p4_ * t3);
    const double up2 = up * up;
    const double out3 = up2 * (p9_ + p10_ * t) + up2 * up * p11_;
    return out1 + out2 + out3;
}

bool Bmp388::read(uint32_t t_us, Sample& out) {
    uint8_t b[7];
    bus_status_ = bsp::i2c::read_regs(addr_, kRegStatus, b, sizeof b);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        error_ = Error::Bus;
        return false;
    }
    error_ = Error::None;
    if (!(b[0] & kStatusDrdyPress)) {
        return false;
    }
    const double t = compensate_temp(u24(&b[4]));
    out.t_us = t_us;
    out.temp_c = static_cast<float>(t);
    out.pressure_pa = static_cast<float>(compensate_pressure(u24(&b[1]), t));
    return true;
}

}  // namespace drivers
