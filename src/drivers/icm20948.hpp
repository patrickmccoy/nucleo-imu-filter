// ICM-20948 9-axis IMU over I2C, with its AK09916 magnetometer read through the chip's own
// auxiliary I2C master, so one burst read returns accel, gyro, temperature and magnetometer.
//
// Output is in SI units in the ICM-20948 accel/gyro axes (as printed on the chip). The
// magnetometer's axes differ (y and z inverted), so the driver rotates them into that frame.
// Mapping to the board's body frame is a separate, later step.
#pragma once

#include <array>
#include <cstdint>

#include "board.hpp"

namespace drivers {

class Icm20948 {
public:
    enum class AccelRange : uint8_t { G2 = 0, G4 = 1, G8 = 2, G16 = 3 };
    enum class GyroRange : uint8_t { Dps250 = 0, Dps500 = 1, Dps1000 = 2, Dps2000 = 3 };

    struct Config {
        uint8_t address = 0x69;  // 0x68 when AD0 is low
        AccelRange accel_range = AccelRange::G4;
        GyroRange gyro_range = GyroRange::Dps500;
        // Output data rate = 1125 Hz / (1 + divider). 1 -> 562.5 Hz.
        // Must be 0..7 (>= 140.6 Hz): the magnetometer copy is refreshed at 137.5 Hz and every
        // refresh has to be seen, or 100 Hz magnetometer samples are lost.
        uint8_t rate_divider = 1;
        // Digital low-pass filter settings (datasheet tables 16 and 18).
        // Gyro 2 -> 119.5 Hz bandwidth, accel 2 -> 111.4 Hz bandwidth.
        uint8_t gyro_dlpf = 2;
        uint8_t accel_dlpf = 2;
    };

    enum class Error : uint8_t {
        None,
        Bus,             // I2C transfer failed; see last_bus_status()
        WrongId,         // WHO_AM_I is not 0xEA
        MagNotFound,     // AK09916 did not answer in bypass mode
        MagWrongId,      // AK09916 WIA2 is not 0x09
        BadConfig,       // rate_divider out of range
        BadData,         // read without a bus error, but the magnetometer status bytes in it
                         // have bits set that read 0: the transfer was corrupted
    };

    struct Sample {
        uint32_t t_us;                      // time of the data-ready edge
        std::array<float, 3> accel_mps2;    // specific force
        std::array<float, 3> gyro_rps;
        float temp_c;
        bool mag_new;                       // a magnetometer measurement not delivered before
        bool mag_overflow;                  // magnetic sensor overflow; mag_uT unusable
        std::array<float, 3> mag_uT;
        // The same readings as raw counts (magnetometer already in the accel/gyro axes), for logging.
        std::array<int16_t, 3> accel_raw;
        std::array<int16_t, 3> gyro_raw;
        int16_t temp_raw;
        std::array<int16_t, 3> mag_raw;
    };

    // Resets the chip and configures it. Takes about 150 ms. Call from a task.
    Error init(const Config& cfg);

    // Burst-reads the latest sample (23 bytes). `t_us` is copied into the result.
    Error read(uint32_t t_us, Sample& out);

    float output_rate_hz() const { return 1125.0f / (1.0f + cfg_.rate_divider); }
    // Count -> SI conversion factors for the raw fields of Sample.
    float accel_scale() const { return accel_scale_; }  // m/s^2 per count
    float gyro_scale() const { return gyro_scale_; }    // rad/s per count
    static constexpr float kMagScale = 0.15f;           // uT per count
    static constexpr float kTempScale = 1.0f / 333.87f; // deg C per count
    static constexpr float kTempOffset = 21.0f;         // deg C
    bsp::i2c::Status last_bus_status() const { return bus_status_; }
    static const char* to_string(Error e);

private:
    Error select_bank(uint8_t bank);
    Error write_reg(uint8_t bank, uint8_t reg, uint8_t value);
    Error read_reg(uint8_t bank, uint8_t reg, uint8_t& value);
    Error setup_magnetometer();

    Config cfg_{};
    uint8_t bank_ = 0xFF;  // unknown until first selected
    float accel_scale_ = 0.0f;
    float gyro_scale_ = 0.0f;
    std::array<int16_t, 3> last_mag_raw_{};
    bsp::i2c::Status bus_status_ = bsp::i2c::Status::Ok;
};

}  // namespace drivers
