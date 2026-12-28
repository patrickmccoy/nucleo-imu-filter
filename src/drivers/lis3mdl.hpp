// LIS3MDL 3-axis magnetometer over I2C, polled (its DRDY pin is not wired).
//
// Output in uT in the chip's own axes. Runs at 80 Hz in ultra-high-performance mode, +-4 gauss
// (+-400 uT: Earth's field plus the breadboard's hard iron fit easily).
//
// The chip's address is 0x1C or 0x1E, set by its SA1 pin. On a board where SA1 floats the
// address changes from one transfer to the next, so the driver finds the chip at either address
// and, when the current one does not answer, tries the other once (counted in address_flips()).
#pragma once

#include <array>
#include <cstdint>

#include "board.hpp"

namespace drivers {

class Lis3mdl {
public:
    static constexpr uint8_t kAddressLow = 0x1C;   // SA1 low
    static constexpr uint8_t kAddressHigh = 0x1E;  // SA1 high

    enum class Error : uint8_t {
        None,
        Bus,      // I2C transfer failed; see last_bus_status()
        WrongId,  // WHO_AM_I is not 0x3D
        NotFound, // no answer at 0x1C or 0x1E
    };

    struct Sample {
        uint32_t t_us;                  // time of the poll that found it
        std::array<float, 3> mag_uT;
        std::array<int16_t, 3> mag_raw;
        bool overrun;                   // a measurement was overwritten before it was read
    };

    Error init();

    // Reads STATUS and the outputs (7 bytes). True if a new measurement was read.
    bool read(uint32_t t_us, Sample& out);
    Error error() const { return error_; }
    uint8_t address() const { return addr_; }
    // Reads that only succeeded at the other address: nonzero means SA1 is not tied.
    uint32_t address_flips() const { return flips_; }

    static constexpr float kRateHz = 80.0f;
    static constexpr float kMagScale = 100.0f / 6842.0f;  // uT per count at +-4 gauss
    bsp::i2c::Status last_bus_status() const { return bus_status_; }
    static const char* to_string(Error e);

private:
    Error write_reg(uint8_t reg, uint8_t value);
    bsp::i2c::Status read_status_and_data(uint8_t* b);

    uint8_t addr_ = kAddressLow;
    uint32_t flips_ = 0;
    Error error_ = Error::None;
    bsp::i2c::Status bus_status_ = bsp::i2c::Status::Ok;
};

}  // namespace drivers
