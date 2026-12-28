#include "drivers/lis3mdl.hpp"

#include <initializer_list>

namespace drivers {

namespace {

constexpr uint8_t kWhoAmIValue = 0x3D;
constexpr uint8_t kRegWhoAmI = 0x0F;
constexpr uint8_t kRegCtrl1 = 0x20;
constexpr uint8_t kRegCtrl2 = 0x21;
constexpr uint8_t kRegCtrl3 = 0x22;
constexpr uint8_t kRegCtrl4 = 0x23;
constexpr uint8_t kRegCtrl5 = 0x24;
constexpr uint8_t kRegStatus = 0x27;   // then OUT_X_L .. OUT_Z_H (0x28..0x2D)
constexpr uint8_t kAutoIncrement = 0x80;  // set in the register address for multi-byte I2C reads

constexpr uint8_t kCtrl1 = 0x7C;   // X/Y ultra-high performance, 80 Hz, temperature sensor off
constexpr uint8_t kCtrl2 = 0x00;   // +-4 gauss
constexpr uint8_t kCtrl3 = 0x00;   // continuous conversion
constexpr uint8_t kCtrl4 = 0x0C;   // Z ultra-high performance, little-endian
constexpr uint8_t kCtrl5 = 0x40;   // block data update
constexpr uint8_t kStatusZyxda = 0x08;
constexpr uint8_t kStatusZyxor = 0x80;

int16_t s16(const uint8_t* b) { return static_cast<int16_t>(b[0] | (b[1] << 8)); }

}  // namespace

const char* Lis3mdl::to_string(Error e) {
    switch (e) {
        case Error::None: return "ok";
        case Error::Bus: return "I2C error";
        case Error::WrongId: return "wrong WHO_AM_I (expected 0x3D)";
        case Error::NotFound: return "no LIS3MDL at 0x1C or 0x1E";
    }
    return "?";
}

Lis3mdl::Error Lis3mdl::write_reg(uint8_t reg, uint8_t value) {
    for (int attempt = 0; attempt < 2; ++attempt) {
        bus_status_ = bsp::i2c::write_regs(addr_, reg, &value, 1);
        if (bus_status_ != bsp::i2c::Status::Nack) {
            break;
        }
        addr_ = addr_ == kAddressLow ? kAddressHigh : kAddressLow;  // SA1 floating: try the other
        ++flips_;
    }
    return bus_status_ == bsp::i2c::Status::Ok ? Error::None : Error::Bus;
}

bsp::i2c::Status Lis3mdl::read_status_and_data(uint8_t* b) {
    for (int attempt = 0; attempt < 2; ++attempt) {
        bus_status_ = bsp::i2c::read_regs(addr_, kRegStatus | kAutoIncrement, b, 7);
        if (bus_status_ != bsp::i2c::Status::Nack) {
            break;
        }
        addr_ = addr_ == kAddressLow ? kAddressHigh : kAddressLow;
        ++flips_;
    }
    return bus_status_;
}

Lis3mdl::Error Lis3mdl::init() {
    flips_ = 0;
    addr_ = 0;
    for (const uint8_t a : {kAddressLow, kAddressHigh}) {
        if (bsp::i2c::probe(a)) {
            addr_ = a;
            break;
        }
    }
    if (addr_ == 0) {
        addr_ = kAddressLow;
        return error_ = Error::NotFound;
    }
    uint8_t id = 0;
    bus_status_ = bsp::i2c::read_regs(addr_, kRegWhoAmI, &id, 1);
    if (bus_status_ != bsp::i2c::Status::Ok) {
        return error_ = Error::Bus;
    }
    if (id != kWhoAmIValue) {
        return error_ = Error::WrongId;
    }
    // Continuous mode last, once the rate and range are set.
    if (write_reg(kRegCtrl1, kCtrl1) != Error::None || write_reg(kRegCtrl2, kCtrl2) != Error::None ||
        write_reg(kRegCtrl4, kCtrl4) != Error::None || write_reg(kRegCtrl5, kCtrl5) != Error::None ||
        write_reg(kRegCtrl3, kCtrl3) != Error::None) {
        return error_ = Error::Bus;
    }
    return error_ = Error::None;
}

bool Lis3mdl::read(uint32_t t_us, Sample& out) {
    uint8_t b[7];
    if (read_status_and_data(b) != bsp::i2c::Status::Ok) {
        error_ = Error::Bus;
        return false;
    }
    error_ = Error::None;
    if (!(b[0] & kStatusZyxda)) {
        return false;
    }
    out.t_us = t_us;
    out.overrun = (b[0] & kStatusZyxor) != 0;
    for (int i = 0; i < 3; ++i) {
        out.mag_raw[i] = s16(&b[1 + 2 * i]);
        out.mag_uT[i] = static_cast<float>(out.mag_raw[i]) * kMagScale;
    }
    return true;
}

}  // namespace drivers
