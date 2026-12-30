// The binary log framing (src/log_protocol.hpp): CRC, COBS, and a golden file that the host
// decoder's tests (tests/python) read back, so firmware and tools/imu.py agree byte for byte.

#include <catch2/catch_test_macros.hpp>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <optional>
#include <string>
#include <vector>

#include "log_protocol.hpp"

using namespace logproto;

namespace {

// Reference COBS decoder, written from the algorithm rather than from encode().
std::optional<std::vector<uint8_t>> cobs_decode(const std::vector<uint8_t>& in) {
    std::vector<uint8_t> out;
    std::size_t i = 0;
    while (i < in.size()) {
        const uint8_t code = in[i++];
        if (code == 0) return std::nullopt;
        for (uint8_t k = 1; k < code; ++k) {
            if (i >= in.size() || in[i] == 0) return std::nullopt;
            out.push_back(in[i++]);
        }
        if (code != 0xFF && i < in.size()) out.push_back(0);
    }
    return out;
}

struct Decoded {
    FrameType type;
    std::vector<uint8_t> payload;
};

// Checks the delimiter and CRC and returns the type and payload.
std::optional<Decoded> decode(const uint8_t* frame, std::size_t n) {
    if (n < 2 || frame[n - 1] != 0) return std::nullopt;
    const std::vector<uint8_t> body(frame, frame + n - 1);
    auto raw = cobs_decode(body);
    if (!raw || raw->size() < 3) return std::nullopt;
    const std::size_t len = raw->size() - 2;
    const uint16_t crc = static_cast<uint16_t>((*raw)[len] | ((*raw)[len + 1] << 8));
    if (crc != crc16(raw->data(), len)) return std::nullopt;
    return Decoded{static_cast<FrameType>((*raw)[0]), std::vector<uint8_t>(raw->begin() + 1, raw->begin() + len)};
}

template <typename T>
std::vector<uint8_t> frame_of(FrameType type, const T& payload) {
    uint8_t buf[kMaxFrame];
    const std::size_t n = encode(type, &payload, sizeof payload, buf);
    return {buf, buf + n};
}

}  // namespace

TEST_CASE("crc16 is CRC-16/CCITT-FALSE") {
    const char* check = "123456789";
    CHECK(crc16(reinterpret_cast<const uint8_t*>(check), 9) == 0x29B1);  // the standard check value
    CHECK(crc16(nullptr, 0) == 0xFFFF);
    // Chaining over two parts equals one pass.
    const auto* p = reinterpret_cast<const uint8_t*>(check);
    CHECK(crc16(p + 4, 5, crc16(p, 4)) == 0x29B1);
}

TEST_CASE("frames round-trip and contain no zero before the delimiter") {
    // Payloads full of zeros and 0xFF, every length up to the maximum.
    for (std::size_t len = 0; len <= kMaxPayload; ++len) {
        for (const uint8_t fill : {uint8_t{0x00}, uint8_t{0xFF}, uint8_t{0x5A}}) {
            std::vector<uint8_t> payload(len, fill);
            if (len > 3) payload[len / 2] = 0;  // a zero in the middle too
            uint8_t frame[kMaxFrame];
            const std::size_t n = encode(FrameType::Text, payload.data(), len, frame);
            REQUIRE(n > 0);
            REQUIRE(n <= kMaxFrame);
            for (std::size_t i = 0; i + 1 < n; ++i) REQUIRE(frame[i] != 0);
            const auto d = decode(frame, n);
            REQUIRE(d);
            CHECK(d->type == FrameType::Text);
            CHECK(d->payload == payload);
        }
    }
}

TEST_CASE("a payload over the maximum is refused") {
    std::vector<uint8_t> payload(kMaxPayload + 1, 1);
    uint8_t frame[kMaxFrame + 8];
    CHECK(encode(FrameType::Text, payload.data(), payload.size(), frame) == 0);
}

TEST_CASE("a corrupted frame fails the CRC") {
    ImuPayload imu{123456, {1, -2, 3}, {-4, 5, -6}, 7};
    auto f = frame_of(FrameType::Imu, imu);
    REQUIRE(decode(f.data(), f.size()));
    f[3] ^= 0x01;
    CHECK_FALSE(decode(f.data(), f.size()));
}

TEST_CASE("payload layouts are packed little-endian") {
    ImuPayload imu{0x04030201u, {0x0605, 0, 0}, {0, 0, 0}, 0};
    const auto d = decode(frame_of(FrameType::Imu, imu).data(), frame_of(FrameType::Imu, imu).size());
    REQUIRE(d);
    REQUIRE(d->payload.size() == 18);
    CHECK(d->payload[0] == 0x01);
    CHECK(d->payload[3] == 0x04);
    CHECK(d->payload[4] == 0x05);
    CHECK(d->payload[5] == 0x06);
}

// A short log with one frame of every type and known values. tests/python/test_imu_tool.py
// decodes the same file with tools/imu.py and checks the values. Regenerate after a protocol
// change with UPDATE_GOLDEN=1 (and update the Python test).
std::vector<uint8_t> golden_log() {
    std::vector<uint8_t> out;
    auto add = [&](const std::vector<uint8_t>& f) { out.insert(out.end(), f.begin(), f.end()); };
    out.push_back(0x00);  // what set_logging() sends first

    InfoPayload info{};
    info.version = kProtocolVersion;
    info.imu_id = kImuIdIcm20948;
    info.gyro_bias_valid = 1;
    info.baro_id = kBaroIdBmp388;
    info.imu_rate_hz = 562.5f;
    info.accel_scale = 9.80665f / 8192.0f;
    info.gyro_scale = 500.0f / 32768.0f * 3.14159265f / 180.0f;
    info.mag_scale = 0.15f;
    info.temp_scale = 1.0f / 333.87f;
    info.temp_offset = 21.0f;
    info.gyro_bias[0] = 0.001f;
    info.gyro_bias[1] = -0.002f;
    info.gyro_bias[2] = 0.003f;
    add(frame_of(FrameType::Info, info));

    for (uint32_t i = 0; i < 4; ++i) {
        ImuPayload imu{1'000'000 + i * 1778, {0, 0, -8192}, {static_cast<int16_t>(i), -1, 2}, 334};
        add(frame_of(FrameType::Imu, imu));
    }
    MagPayload mag{1'001'778, {100, -200, 300}, 0};
    add(frame_of(FrameType::Mag, mag));
    BaroPayload baro{1'002'000, 83500.25f, 22.5f};
    add(frame_of(FrameType::Baro, baro));

    AttitudePayload att{};
    att.t_us = 1'005'334;
    att.q[0] = 1.0f;
    att.gyro_bias[2] = 0.0005f;
    att.flags = kAttFlagInitialized | kAttFlagHeading;
    att.update_cycles = 4500;
    att.filter = static_cast<uint8_t>(FilterId::Mekf);
    att.imu = 1;  // the LSM6DSOX feeds the filters
    att.tilt_sigma = 0.0015f;
    att.heading_sigma = 0.0025f;
    att.gyro_bias_sigma_z = 0.0001f;
    add(frame_of(FrameType::Attitude, att));

    AltitudePayload alt{1'005'334, 0.25f, -0.01f, 0.06f, 0.3f, 0.02f, 0.003f,
                        kAltFlagInitialized | kAltFlagAtRest, 0, 800};
    add(frame_of(FrameType::Altitude, alt));

    StatsPayload stats{1'005'334, 562, 98, 0, 0, 0, 0, 49, 0, 7};
    add(frame_of(FrameType::Stats, stats));

    // The second IMU (protocol 7): scales, two samples, a magnetometer sample, counters.
    Info2Payload info2{};
    info2.imu_id = kImuIdLsm6dsox;
    info2.mag_id = kMagIdLis3mdl;
    info2.gyro_bias_valid = 1;
    info2.imu_rate_hz = 416.0f;
    info2.mag_rate_hz = 80.0f;
    info2.accel_scale = 0.122e-3f * 9.80665f;
    info2.gyro_scale = 17.5e-3f * 3.14159265f / 180.0f;
    info2.mag_scale = 100.0f / 6842.0f;
    info2.temp_scale = 1.0f / 256.0f;
    info2.temp_offset = 25.0f;
    info2.gyro_bias[1] = 0.004f;
    add(frame_of(FrameType::Info2, info2));
    for (uint32_t i = 0; i < 2; ++i) {
        ImuPayload imu2{1'000'500 + i * 2404, {0, 0, 8197}, {0, static_cast<int16_t>(-i), 0}, -512};
        add(frame_of(FrameType::Imu2, imu2));
    }
    MagPayload mag2{1'002'904, {684, -6842, 0}, kMagFlagOverflow};
    add(frame_of(FrameType::Mag2, mag2));
    Stats2Payload stats2{1'005'334, 405, 79, 1, 2, 0, 3, 4};
    add(frame_of(FrameType::Stats2, stats2));

    const char text[] = "hello from the board";
    uint8_t buf[kMaxFrame];
    const std::size_t n = encode(FrameType::Text, text, sizeof text - 1, buf);
    out.insert(out.end(), buf, buf + n);

    out.insert(out.end(), {0x12, 0x34, 0x00});  // garbage: one bad frame, then resync
    return out;
}

TEST_CASE("the golden log file matches the encoder") {
    const std::string path = std::string(TEST_DATA_DIR) + "/golden_log.bin";
    const std::vector<uint8_t> want = golden_log();
    if (const char* u = std::getenv("UPDATE_GOLDEN"); u && std::strcmp(u, "1") == 0) {
        std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(want.data()),
                                                    static_cast<std::streamsize>(want.size()));
    }
    std::ifstream f(path, std::ios::binary);
    REQUIRE(f.good());
    const std::vector<uint8_t> have((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    CHECK(have == want);
}
