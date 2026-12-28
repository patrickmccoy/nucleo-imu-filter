// LSM6DSOX 6-axis IMU (accelerometer and gyro) over I2C, data-ready on INT1.
//
// Output is in SI units in the chip's own axes (as marked on the breakout). Mapping to the
// board's body frame is a separate step, as for the ICM-20948.
#pragma once

#include <array>
#include <cstdint>

#include "board.hpp"

namespace drivers {

class Lsm6dsox {
public:
    enum class AccelRange : uint8_t { G2 = 0, G16 = 1, G4 = 2, G8 = 3 };   // FS_XL encoding
    enum class GyroRange : uint8_t { Dps250 = 0, Dps500 = 1, Dps1000 = 2, Dps2000 = 3 };
    enum class Rate : uint8_t { Hz104 = 4, Hz208 = 5, Hz416 = 6, Hz833 = 7 };  // ODR encoding

    struct Config {
        uint8_t address = 0x6A;  // 0x6B when SA0 is high
        AccelRange accel_range = AccelRange::G4;
        GyroRange gyro_range = GyroRange::Dps500;
        Rate rate = Rate::Hz416;  // accel and gyro together
    };

    enum class Error : uint8_t {
        None,
        Bus,      // I2C transfer failed; see last_bus_status()
        WrongId,  // WHO_AM_I is not 0x6C
        Reset,    // the software reset did not finish
    };

    struct Sample {
        uint32_t t_us;                     // time of the data-ready edge
        std::array<float, 3> accel_mps2;   // specific force
        std::array<float, 3> gyro_rps;
        float temp_c;
        std::array<int16_t, 3> accel_raw;
        std::array<int16_t, 3> gyro_raw;
        int16_t temp_raw;
    };

    // Resets the chip and configures it: BDU, pulsed data-ready on INT1. Call from a task.
    Error init(const Config& cfg);

    // Burst-reads temperature, gyro and accel (14 bytes). `t_us` is copied into the result.
    Error read(uint32_t t_us, Sample& out);

    float output_rate_hz() const { return rate_hz(cfg_.rate); }
    float accel_scale() const { return accel_scale_; }  // m/s^2 per count
    float gyro_scale() const { return gyro_scale_; }    // rad/s per count
    static constexpr float kTempScale = 1.0f / 256.0f;  // deg C per count
    static constexpr float kTempOffset = 25.0f;         // deg C
    bsp::i2c::Status last_bus_status() const { return bus_status_; }
    static const char* to_string(Error e);
    static float rate_hz(Rate r);

private:
    Error write_reg(uint8_t reg, uint8_t value);
    Error read_reg(uint8_t reg, uint8_t& value);

    Config cfg_{};
    float accel_scale_ = 0.0f;
    float gyro_scale_ = 0.0f;
    bsp::i2c::Status bus_status_ = bsp::i2c::Status::Ok;
};

}  // namespace drivers
