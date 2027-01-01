// Binary log stream: frame layout shared with the host decoder (tools/imu.py).
//
// Each frame is  COBS( type | payload | crc16 ) 0x00
//   - type: one byte, FrameType below
//   - payload: little-endian, packed, layout per type below
//   - crc16: CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over type and payload, little-endian
//   - COBS removes every 0x00 from the frame, so 0x00 marks the end of each frame and a reader
//     can resynchronise after lost bytes by skipping to the next 0x00.
//
// Sensor values are raw counts in the ICM-20948 accel/gyro axes (the magnetometer already rotated
// into them); the Info frame carries the scale factors to convert them to SI units. Attitude frames
// carry the on-board filter's output, for comparison with a replay of the same log on the host. Bump
// kProtocolVersion whenever a layout changes, and update tools/imu.py to match.
#pragma once

#include <cstddef>
#include <cstdint>

namespace logproto {

inline constexpr uint8_t kProtocolVersion = 10;  // 3: filter id in Attitude frames; 4: uncertainties;
                                                // 5: Baro frames, baro counters in Stats;
                                                // 6: Altitude frames;
                                                // 7: second IMU (Imu2, Mag2, Info2, Stats2);
                                                // 8: rejected-sample counts in Stats and Stats2;
                                                // 9: Attitude frames say which IMU feeds the filters
                                                // 10: Info may have imu_id 0 (no ICM-20948: Info and
                                                //     Stats still come once a second, with no IMU)

enum class FrameType : uint8_t {
    Imu = 0x01,    // every accel/gyro sample
    Mag = 0x02,    // every new magnetometer sample
    Attitude = 0x03,  // the on-board filters' estimates, at most every kAttitudeLogPeriodUs
    Baro = 0x04,   // every new barometer measurement (50 Hz)
    Altitude = 0x05,  // the vertical filter's estimate, with each pair of Attitude frames
    Imu2 = 0x06,   // every sample of the second IMU (LSM6DSOX): ImuPayload, scales in Info2
    Mag2 = 0x07,   // every sample of the second magnetometer (LIS3MDL): MagPayload, flag = overrun
    Info = 0x10,   // at log start and once a second: scales, rate, current gyro bias
    Stats = 0x11,  // once a second: counters
    Info2 = 0x12,  // the second IMU's scales, rates and gyro bias, at log start and once a second
    Stats2 = 0x13, // the second IMU's counters, once a second
    Text = 0x20,   // console text while logging (UTF-8, no terminator)
};

#pragma pack(push, 1)
struct ImuPayload {
    uint32_t t_us;      // TIM2 time of the data-ready edge
    int16_t accel[3];   // counts; * Info.accel_scale -> m/s^2 (specific force)
    int16_t gyro[3];    // counts; * Info.gyro_scale -> rad/s (gyro bias not removed)
    int16_t temp;       // counts; * Info.temp_scale + Info.temp_offset -> deg C
};

struct MagPayload {
    uint32_t t_us;      // time of the IMU sample that delivered it (AK09916 measures at 100 Hz)
    int16_t mag[3];     // counts in the accel/gyro axes; * Info.mag_scale -> uT
    uint8_t flags;      // bit 0: magnetic sensor overflow (values unusable)
};

struct AttitudePayload {
    uint32_t t_us;        // time of the IMU sample the estimate includes
    float q[4];           // q_nb (w, x, y, z): body (FRD) -> NED
    float gyro_bias[3];   // rad/s, the filter's estimate (on top of the boot gyro bias)
    uint8_t flags;        // bit 0: initialized, bit 1: heading from the magnetometer
    uint8_t status;       // fusion::Status of the last IMU update
    uint16_t update_cycles;  // CPU cycles of that update (100 per us), saturated at 65535
    uint8_t filter;       // FilterId: which estimator this is, when several run side by side
    uint8_t imu;          // which IMU feeds the filters: 0 ICM-20948, 1 LSM6DSOX (protocol 9; 0 before)
    uint8_t reserved[2];
    // 1-sigma uncertainties (rad, rad/s) from filters that keep a covariance; 0 from the others.
    float tilt_sigma;
    float heading_sigma;
    float gyro_bias_sigma_z;
};

struct BaroPayload {
    uint32_t t_us;        // time of the read; the measurement is up to one poll period (16 ms) older
    float pressure_pa;    // compensated with the chip's factory calibration
    float temp_c;         // the barometer's own temperature
};

struct AltitudePayload {
    uint32_t t_us;           // time of the IMU sample the estimate includes
    float height_m;          // up, from where the filter started (its reference pressure)
    float vz_mps;            // up positive
    float accel_bias_mps2;   // estimated vertical accelerometer bias
    float baro_height_m;     // the last barometer reading as height, before fusion
    float height_sigma_m;
    float vz_sigma_mps;
    uint8_t flags;           // bit 0: initialized, bit 1: at rest
    uint8_t status;          // fusion::Status of the last IMU update
    uint16_t update_cycles;  // CPU cycles of that update, saturated at 65535
};

// Attitude filters, as numbered in Attitude frames (tools/imu.py FILTER_NAMES matches).
enum class FilterId : uint8_t {
    Mahony = 0,
    Mekf = 1,
};

struct InfoPayload {
    uint8_t version;    // kProtocolVersion
    uint8_t imu_id;     // 1 = ICM-20948, 0 = none (protocol 10)
    uint8_t gyro_bias_valid;  // 1 once the gyro bias has been measured at rest
    uint8_t baro_id;    // 0 = none, 1 = BMP388 (protocol 5; reserved before)
    float imu_rate_hz;
    float accel_scale;  // m/s^2 per count
    float gyro_scale;   // rad/s per count
    float mag_scale;    // uT per count
    float temp_scale;   // deg C per count
    float temp_offset;  // deg C
    float gyro_bias[3];  // rad/s, estimated on the board; subtract from gyro
};

struct StatsPayload {
    uint32_t t_us;
    uint32_t imu_samples;     // since the last Stats frame
    uint32_t mag_samples;
    uint32_t missed;          // data-ready edges with no read
    uint32_t bus_errors;
    uint32_t int_glitches;
    uint32_t uart_dropped;    // bytes dropped since boot because the transmit buffer was full
    uint32_t baro_samples;    // protocol 5
    uint32_t baro_errors;     // failed barometer reads
    uint32_t rejected;        // protocol 8: read but implausible, not logged as Imu frames
};
// Second IMU (protocol 7). Imu2 and Mag2 frames reuse ImuPayload and MagPayload, in that chip's
// own axes and counts.
struct Info2Payload {
    uint8_t imu_id;           // 2 = LSM6DSOX, 0 = none
    uint8_t mag_id;           // 1 = LIS3MDL, 0 = none
    uint8_t gyro_bias_valid;
    uint8_t reserved;
    float imu_rate_hz;
    float mag_rate_hz;
    float accel_scale;        // m/s^2 per count
    float gyro_scale;         // rad/s per count
    float mag_scale;          // uT per count
    float temp_scale;         // deg C per count
    float temp_offset;        // deg C
    float gyro_bias[3];       // rad/s, measured at rest on the board, chip axes
};

struct Stats2Payload {
    uint32_t t_us;
    uint32_t imu_samples;     // since the last Stats2 frame
    uint32_t mag_samples;
    uint32_t missed;
    uint32_t bus_errors;
    uint32_t int_glitches;
    uint32_t mag_overruns;
    uint32_t rejected;        // protocol 8
};
#pragma pack(pop)

inline constexpr uint8_t kImuIdNone = 0;
inline constexpr uint8_t kImuIdIcm20948 = 1;
inline constexpr uint8_t kImuIdLsm6dsox = 2;
inline constexpr uint8_t kMagIdLis3mdl = 1;
inline constexpr uint8_t kBaroIdNone = 0;
inline constexpr uint8_t kBaroIdBmp388 = 1;
inline constexpr uint8_t kMagFlagOverflow = 1U << 0;
inline constexpr uint8_t kAttFlagInitialized = 1U << 0;
inline constexpr uint8_t kAttFlagHeading = 1U << 1;
inline constexpr uint8_t kAltFlagInitialized = 1U << 0;
inline constexpr uint8_t kAltFlagAtRest = 1U << 1;  // rest detected: height held, pressure changes to the reference
// Attitude frames (and Altitude) every IMU sample at least this far from the last logged one:
// every 5th ICM-20948 sample (112.5 Hz), every 4th LSM6DSOX sample (~101 Hz).
inline constexpr uint32_t kAttitudeLogPeriodUs = 7'500;

// Largest payload: Text frames are cut to this length.
inline constexpr std::size_t kMaxPayload = 120;
// type + payload + crc, plus COBS overhead (1 per 254 bytes, +1) and the delimiter.
inline constexpr std::size_t kMaxFrame = 1 + kMaxPayload + 2 + 2 + 1;

static_assert(sizeof(ImuPayload) == 18);
static_assert(sizeof(MagPayload) == 11);
static_assert(sizeof(InfoPayload) == 40);
static_assert(sizeof(AttitudePayload) == 52);
static_assert(sizeof(AttitudePayload) <= kMaxPayload);
static_assert(sizeof(StatsPayload) == 40);
static_assert(sizeof(BaroPayload) == 12);
static_assert(sizeof(AltitudePayload) == 32);
static_assert(sizeof(InfoPayload) <= kMaxPayload);
static_assert(sizeof(Info2Payload) == 44);
static_assert(sizeof(Stats2Payload) == 32);

inline uint16_t crc16(const uint8_t* data, std::size_t len, uint16_t crc = 0xFFFF) {
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i] << 8);
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

// Builds a complete frame (COBS-encoded, with the 0x00 delimiter) in `out`, which must hold
// kMaxFrame bytes. Returns the frame length, or 0 if the payload is too long.
inline std::size_t encode(FrameType type, const void* payload, std::size_t len, uint8_t* out) {
    if (len > kMaxPayload) {
        return 0;
    }
    uint8_t raw[1 + kMaxPayload + 2];
    raw[0] = static_cast<uint8_t>(type);
    const auto* p = static_cast<const uint8_t*>(payload);
    for (std::size_t i = 0; i < len; ++i) {
        raw[1 + i] = p[i];
    }
    const uint16_t crc = crc16(raw, 1 + len);
    raw[1 + len] = static_cast<uint8_t>(crc & 0xFF);
    raw[2 + len] = static_cast<uint8_t>(crc >> 8);
    const std::size_t raw_len = len + 3;

    // COBS: each code byte gives the distance to the next zero (or block end after 254 bytes).
    std::size_t code_pos = 0;
    std::size_t o = 1;
    uint8_t code = 1;
    for (std::size_t i = 0; i < raw_len; ++i) {
        if (raw[i] == 0) {
            out[code_pos] = code;
            code_pos = o++;
            code = 1;
        } else {
            out[o++] = raw[i];
            if (++code == 0xFF) {
                out[code_pos] = code;
                code_pos = o++;
                code = 1;
            }
        }
    }
    out[code_pos] = code;
    out[o++] = 0x00;
    return o;
}

}  // namespace logproto
