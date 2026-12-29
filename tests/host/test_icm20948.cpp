// The ICM-20948 driver (src/drivers/icm20948.cpp) against a register-level model of the chip and
// its AK09916 magnetometer on a simulated I2C bus.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include "drivers/icm20948.hpp"
#include "fakes/fake_chips.hpp"

using Catch::Approx;
using drivers::Icm20948;

namespace {

struct Rig {
    fake::Bus& bus = fake::Bus::instance();
    std::unique_ptr<fake::Icm20948> icm = std::make_unique<fake::Icm20948>();
    std::unique_ptr<fake::Ak09916> ak = std::make_unique<fake::Ak09916>(*icm);
    Icm20948 drv;
    Rig() {
        bus.reset();
        bus.attach(0x69, icm.get());
        bus.attach(0x0C, ak.get());
    }
    ~Rig() { bus.reset(); }
};

constexpr float kG = 9.80665f;

}  // namespace

TEST_CASE("ICM-20948: init configures the chip for 562.5 Hz, +-4 g, +-500 deg/s") {
    Rig r;
    REQUIRE(r.drv.init(Icm20948::Config{}) == Icm20948::Error::None);
    CHECK(r.icm->resets == 1);
    CHECK(r.icm->reg(0, 0x06) == 0x01);  // PWR_MGMT_1: awake, auto clock
    CHECK(r.icm->reg(0, 0x07) == 0x00);  // PWR_MGMT_2: all axes on
    CHECK(r.icm->reg(2, 0x00) == 1);     // GYRO_SMPLRT_DIV
    CHECK(r.icm->reg(2, 0x01) == ((2 << 3) | (1 << 1) | 1));  // GYRO_CONFIG_1: DLPF 2, 500 dps, FCHOICE
    CHECK(r.icm->reg(2, 0x10) == 0);     // ACCEL_SMPLRT_DIV_1
    CHECK(r.icm->reg(2, 0x11) == 1);     // ACCEL_SMPLRT_DIV_2
    CHECK(r.icm->reg(2, 0x14) == ((2 << 3) | (1 << 1) | 1));  // ACCEL_CONFIG: DLPF 2, 4 g, FCHOICE
    CHECK(r.icm->reg(2, 0x09) == 1);     // ODR_ALIGN_EN
    // The AK09916 read through the aux I2C master: 9 bytes from ST1 at 137.5 Hz.
    CHECK(r.icm->reg(3, 0x00) == 3);
    CHECK(r.icm->reg(3, 0x03) == (0x80 | 0x0C));
    CHECK(r.icm->reg(3, 0x04) == 0x10);
    CHECK(r.icm->reg(3, 0x05) == (0x80 | 9));
    CHECK(r.icm->reg(0, 0x03) == 0x20);  // USER_CTRL: I2C master on
    CHECK(r.ak->reg(0x31) == 0x08);      // AK09916 continuous 100 Hz
    // Bypass off again (the AK09916 is off our bus), data-ready interrupt on, bank 0 selected.
    CHECK_FALSE(r.icm->bypass());
    CHECK(r.icm->reg(0, 0x11) == 0x01);
    CHECK(r.icm->bank() == 0);
    CHECK(r.bus.recoveries() == 1);  // the bus is clocked free in bypass mode

    CHECK(r.drv.output_rate_hz() == Approx(562.5f));
    CHECK(r.drv.accel_scale() == Approx(kG / 8192.0f));
    CHECK(r.drv.gyro_scale() == Approx(500.0f / 32768.0f * 3.14159265f / 180.0f));
}

TEST_CASE("ICM-20948: other ranges set the scale factors") {
    Rig r;
    Icm20948::Config c;
    c.accel_range = Icm20948::AccelRange::G16;
    c.gyro_range = Icm20948::GyroRange::Dps2000;
    c.rate_divider = 0;
    REQUIRE(r.drv.init(c) == Icm20948::Error::None);
    CHECK(r.drv.accel_scale() == Approx(kG / 2048.0f));
    CHECK(r.drv.gyro_scale() == Approx(2000.0f / 32768.0f * 3.14159265f / 180.0f));
    CHECK(r.drv.output_rate_hz() == Approx(1125.0f));
    CHECK(r.icm->reg(2, 0x14) == ((2 << 3) | (3 << 1) | 1));
}

TEST_CASE("ICM-20948: init reports what is wrong") {
    SECTION("rate divider out of range") {
        Rig r;
        Icm20948::Config c;
        c.rate_divider = 8;
        CHECK(r.drv.init(c) == Icm20948::Error::BadConfig);
        CHECK(r.bus.transfers() == 0);
    }
    SECTION("another chip at the address") {
        Rig r;
        r.icm->set_who_am_i(0x71);
        CHECK(r.drv.init(Icm20948::Config{}) == Icm20948::Error::WrongId);
    }
    SECTION("nothing at the address") {
        Rig r;
        r.bus.detach(0x69);
        CHECK(r.drv.init(Icm20948::Config{}) == Icm20948::Error::Bus);
        CHECK(r.drv.last_bus_status() == bsp::i2c::Status::Nack);
    }
    SECTION("magnetometer missing") {
        Rig r;
        r.ak->absent = true;
        CHECK(r.drv.init(Icm20948::Config{}) == Icm20948::Error::MagNotFound);
    }
    SECTION("magnetometer with the wrong id") {
        Rig r;
        r.ak->set_wia2(0x05);
        CHECK(r.drv.init(Icm20948::Config{}) == Icm20948::Error::MagWrongId);
    }
    for (const auto e : {Icm20948::Error::None, Icm20948::Error::Bus, Icm20948::Error::WrongId,
                         Icm20948::Error::MagNotFound, Icm20948::Error::MagWrongId, Icm20948::Error::BadConfig}) {
        CHECK(std::string(Icm20948::to_string(e)) != "?");
    }
}

TEST_CASE("ICM-20948: a failed transfer at any step of init is reported, and a retry succeeds") {
    int steps = 0;
    {
        Rig r;
        REQUIRE(r.drv.init(Icm20948::Config{}) == Icm20948::Error::None);
        steps = r.bus.transfers();
    }
    REQUIRE(steps > 20);
    for (int k = 0; k < steps; ++k) {
        Rig r;
        r.bus.fail_transfer(k, bsp::i2c::Status::Timeout);
        INFO("failing transfer " << k);
        CHECK(r.drv.init(Icm20948::Config{}) == Icm20948::Error::Bus);
        CHECK(r.drv.last_bus_status() == bsp::i2c::Status::Timeout);
        CHECK(r.drv.init(Icm20948::Config{}) == Icm20948::Error::None);  // as init_until_ok does
    }
}

TEST_CASE("ICM-20948: read converts counts and maps the magnetometer axes") {
    Rig r;
    REQUIRE(r.drv.init(Icm20948::Config{}) == Icm20948::Error::None);
    // Accel (0, 0, -1 g), gyro (+1, -1, +0.5) x 65.536 counts per deg/s, 0 counts = 21 C;
    // magnetometer in the AK09916's axes, with DRDY.
    r.icm->set_data({0, 0, -8192}, {66, -66, 33}, 0, {200, -300, 400}, 0x01, 0x00);
    Icm20948::Sample s{};
    REQUIRE(r.drv.read(42, s) == Icm20948::Error::None);
    CHECK(s.t_us == 42);
    CHECK(s.accel_raw[2] == -8192);
    CHECK(s.accel_mps2[2] == Approx(-kG));
    CHECK(s.gyro_raw[1] == -66);
    CHECK(s.gyro_rps[0] == Approx(66 * 500.0f / 32768.0f * 3.14159265f / 180.0f));
    CHECK(s.temp_c == Approx(21.0f));
    REQUIRE(s.mag_new);
    CHECK_FALSE(s.mag_overflow);
    // x stays, y and z flip into the accel/gyro axes.
    CHECK(s.mag_raw[0] == 200);
    CHECK(s.mag_raw[1] == 300);
    CHECK(s.mag_raw[2] == -400);
    CHECK(s.mag_uT[2] == Approx(-400 * 0.15f));

    // Extremes: big-endian sign handling and full scale.
    r.icm->set_data({32767, -32768, 1}, {-1, 256, -256}, 3339, {}, 0x00);
    REQUIRE(r.drv.read(43, s) == Icm20948::Error::None);
    CHECK(s.accel_raw[0] == 32767);
    CHECK(s.accel_raw[1] == -32768);
    CHECK(s.gyro_raw[0] == -1);
    CHECK(s.gyro_raw[1] == 256);
    CHECK(s.gyro_raw[2] == -256);
    CHECK(s.temp_c == Approx(31.0f).margin(0.01));
}

TEST_CASE("ICM-20948: a magnetometer sample counts as new once") {
    Rig r;
    REQUIRE(r.drv.init(Icm20948::Config{}) == Icm20948::Error::None);
    Icm20948::Sample s{};
    // The aux master's copy is read again before it changes: not new the second time.
    r.icm->set_data({}, {}, 0, {10, 20, 30}, 0x01);
    REQUIRE(r.drv.read(1, s) == Icm20948::Error::None);
    CHECK(s.mag_new);
    REQUIRE(r.drv.read(2, s) == Icm20948::Error::None);
    CHECK_FALSE(s.mag_new);
    // New values without DRDY: not a finished measurement.
    r.icm->set_data({}, {}, 0, {11, 21, 31}, 0x00);
    REQUIRE(r.drv.read(3, s) == Icm20948::Error::None);
    CHECK_FALSE(s.mag_new);
    // DRDY and new values: new. Overflow is passed on.
    r.icm->set_data({}, {}, 0, {11, 21, 31}, 0x01, 0x08);
    REQUIRE(r.drv.read(4, s) == Icm20948::Error::None);
    CHECK(s.mag_new);
    CHECK(s.mag_overflow);
}

TEST_CASE("ICM-20948: a failed read is reported, and the next read selects the bank again") {
    Rig r;
    REQUIRE(r.drv.init(Icm20948::Config{}) == Icm20948::Error::None);
    Icm20948::Sample s{};
    r.bus.fail_transfer(0, bsp::i2c::Status::ArbitrationLost);
    CHECK(r.drv.read(1, s) == Icm20948::Error::Bus);
    CHECK(r.drv.last_bus_status() == bsp::i2c::Status::ArbitrationLost);
    CHECK(r.drv.read(2, s) == Icm20948::Error::None);
    // Bank 0 stays selected after init, so a read is the burst alone: one transfer.
    const int before = r.bus.transfers();
    CHECK(r.drv.read(3, s) == Icm20948::Error::None);
    CHECK(r.bus.transfers() == before + 1);
}

TEST_CASE("ICM-20948: a burst with impossible magnetometer status bits is corrupt") {
    Rig r;
    REQUIRE(r.drv.init(Icm20948::Config{}) == Icm20948::Error::None);
    Icm20948::Sample s{};
    // ST2 bits 4-6 change from sample to sample on the real chip, and HOFL is bit 3: all fine.
    for (const uint8_t st2 : {0x00, 0x10, 0x50, 0x70, 0x08}) {
        r.icm->set_data({}, {}, 0, {1, 2, 3}, 0x01, st2);
        CHECK(r.drv.read(1, s) == Icm20948::Error::None);
    }
    // ST1 has only DRDY and DOR; ST2 bits 0-2 always read 0.
    for (const auto& [st1, st2] : {std::pair<uint8_t, uint8_t>{0x04, 0x00}, {0x81, 0x00}, {0x01, 0x01}, {0x01, 0x04}}) {
        r.icm->set_data({}, {}, 0, {1, 2, 3}, st1, st2);
        CHECK(r.drv.read(2, s) == Icm20948::Error::BadData);
    }
    CHECK(std::string(Icm20948::to_string(Icm20948::Error::BadData)).find("corrupt") != std::string::npos);
}
