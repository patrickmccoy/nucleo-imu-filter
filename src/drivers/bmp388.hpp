// BMP388 barometer over I2C: pressure and temperature, compensated with the chip's factory
// calibration (datasheet section 9.1, floating-point version).
//
// Runs in normal mode at 50 Hz with 8x pressure and 1x temperature oversampling and the chip's
// IIR filter off, so logs hold the raw noise and the fusion filter does all the smoothing.
// The caller polls read() a little faster than 50 Hz; it reports whether a new measurement was
// waiting. There is no interrupt line: a sample is up to one poll period old when read.
#pragma once

#include <cstdint>

#include "board.hpp"

namespace drivers {

class Bmp388 {
public:
    enum class Error : uint8_t {
        None,
        Bus,        // I2C transfer failed; see last_bus_status()
        NotFound,   // nothing answered at 0x77 or 0x76
        WrongId,    // CHIP_ID is not 0x50
        Config,     // the chip flagged the configuration as invalid (ERR_REG conf_err)
    };

    struct Sample {
        uint32_t t_us;        // time of the read (the measurement is up to one poll period older)
        float pressure_pa;
        float temp_c;
    };

    // Finds the chip (0x77, then 0x76), resets it, reads its calibration and starts 50 Hz
    // measurements. Takes about 10 ms. Call from a task.
    Error init();

    // Reads status and data in one 7-byte burst. Returns true with `out` filled if a new pressure
    // measurement was waiting; false if not, or on a bus error (then error() is Bus).
    bool read(uint32_t t_us, Sample& out);

    uint8_t address() const { return addr_; }
    static constexpr float kRateHz = 50.0f;
    Error error() const { return error_; }
    bsp::i2c::Status last_bus_status() const { return bus_status_; }
    static const char* to_string(Error e);

private:
    Error write_reg(uint8_t reg, uint8_t value);
    Error read_calibration();
    double compensate_temp(uint32_t raw);
    double compensate_pressure(uint32_t raw, double t) const;

    // Calibration coefficients, already scaled to floating point (datasheet 9.1).
    double t1_ = 0, t2_ = 0, t3_ = 0;
    double p1_ = 0, p2_ = 0, p3_ = 0, p4_ = 0, p5_ = 0, p6_ = 0, p7_ = 0, p8_ = 0, p9_ = 0, p10_ = 0, p11_ = 0;
    uint8_t addr_ = 0;
    Error error_ = Error::None;
    bsp::i2c::Status bus_status_ = bsp::i2c::Status::Ok;
};

}  // namespace drivers
