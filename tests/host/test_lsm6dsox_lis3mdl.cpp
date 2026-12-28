// The second IMU's drivers (src/drivers/lsm6dsox.cpp, lis3mdl.cpp) against register models.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <string>

#include "drivers/lis3mdl.hpp"
#include "drivers/lsm6dsox.hpp"
#include "fakes/fake_chips.hpp"

using Catch::Approx;
using drivers::Lis3mdl;
using drivers::Lsm6dsox;

namespace {

constexpr float kG = 9.80665f;
constexpr float kDegToRad = 3.14159265358979f / 180.0f;

struct LsmRig {
    fake::Bus& bus = fake::Bus::instance();
    fake::Lsm6dsox chip;
    Lsm6dsox drv;
    LsmRig() {
        bus.reset();
        bus.attach(0x6A, &chip);
    }
    ~LsmRig() { bus.reset(); }
};

struct LisRig {
    fake::Bus& bus = fake::Bus::instance();
    fake::Lis3mdl chip;
    fake::Gate low{chip};
    fake::Gate high{chip};
    Lis3mdl drv;
    LisRig() {
        bus.reset();
        bus.attach(0x1C, &low);
        bus.attach(0x1E, &high);
        high.enabled = false;  // SA1 tied low
    }
    ~LisRig() { bus.reset(); }
};

}  // namespace

TEST_CASE("LSM6DSOX: init resets the chip and sets 416 Hz, +-4 g, +-500 dps, pulsed data-ready on INT1") {
    LsmRig r;
    REQUIRE(r.drv.init(Lsm6dsox::Config{}) == Lsm6dsox::Error::None);
    CHECK(r.chip.resets == 1);
    CHECK(r.chip.reg(0x12) == 0x44);  // CTRL3_C: BDU, IF_INC
    CHECK(r.chip.reg(0x0B) == 0x80);  // data-ready pulsed
    CHECK(r.chip.reg(0x0D) == 0x01);  // INT1: accel data-ready
    CHECK(r.chip.reg(0x18) == 0xE2);  // CTRL9_XL: I3C off
    CHECK(r.chip.reg(0x10) == 0x68);  // CTRL1_XL: 416 Hz, +-4 g
    CHECK(r.chip.reg(0x11) == 0x64);  // CTRL2_G: 416 Hz, 500 dps
    // ODR is written last: it starts the sensors.
    const auto& log = r.bus.log();
    REQUIRE(log.size() >= 2);
    CHECK(log.back().reg == 0x11);
    CHECK(r.drv.output_rate_hz() == Approx(416.0f));
    CHECK(r.drv.accel_scale() == Approx(0.122e-3f * kG));
    CHECK(r.drv.gyro_scale() == Approx(17.5e-3f * kDegToRad));
}

TEST_CASE("LSM6DSOX: ranges and rates set the scale factors") {
    LsmRig r;
    Lsm6dsox::Config c;
    c.accel_range = Lsm6dsox::AccelRange::G16;
    c.gyro_range = Lsm6dsox::GyroRange::Dps2000;
    c.rate = Lsm6dsox::Rate::Hz104;
    REQUIRE(r.drv.init(c) == Lsm6dsox::Error::None);
    CHECK(r.drv.accel_scale() == Approx(0.488e-3f * kG));
    CHECK(r.drv.gyro_scale() == Approx(70e-3f * kDegToRad));
    CHECK(r.drv.output_rate_hz() == Approx(104.0f));
    CHECK(r.chip.reg(0x10) == 0x44);
    for (const auto rate : {Lsm6dsox::Rate::Hz208, Lsm6dsox::Rate::Hz833}) {
        CHECK(Lsm6dsox::rate_hz(rate) > 0.0f);
    }
    CHECK(Lsm6dsox::rate_hz(static_cast<Lsm6dsox::Rate>(0)) == 0.0f);
}

TEST_CASE("LSM6DSOX: init reports what is wrong") {
    SECTION("another chip") {
        LsmRig r;
        r.chip.set_who_am_i(0x6B);
        CHECK(r.drv.init(Lsm6dsox::Config{}) == Lsm6dsox::Error::WrongId);
    }
    SECTION("nothing there") {
        LsmRig r;
        r.bus.detach(0x6A);
        CHECK(r.drv.init(Lsm6dsox::Config{}) == Lsm6dsox::Error::Bus);
        CHECK(r.drv.last_bus_status() == bsp::i2c::Status::Nack);
    }
    SECTION("reset never finishes") {
        LsmRig r;
        r.chip.reset_reads = 1000;
        CHECK(r.drv.init(Lsm6dsox::Config{}) == Lsm6dsox::Error::Reset);
    }
    for (const auto e : {Lsm6dsox::Error::None, Lsm6dsox::Error::Bus, Lsm6dsox::Error::WrongId, Lsm6dsox::Error::Reset}) {
        CHECK(std::string(Lsm6dsox::to_string(e)) != "?");
    }
}

TEST_CASE("LSM6DSOX: a failed transfer at any step of init is reported") {
    int steps = 0;
    {
        LsmRig r;
        REQUIRE(r.drv.init(Lsm6dsox::Config{}) == Lsm6dsox::Error::None);
        steps = r.bus.transfers();
    }
    REQUIRE(steps >= 8);
    for (int k = 0; k < steps; ++k) {
        LsmRig r;
        r.bus.fail_transfer(k, bsp::i2c::Status::Timeout);
        INFO("failing transfer " << k);
        CHECK(r.drv.init(Lsm6dsox::Config{}) == Lsm6dsox::Error::Bus);
        CHECK(r.drv.init(Lsm6dsox::Config{}) == Lsm6dsox::Error::None);
    }
}

TEST_CASE("LSM6DSOX: read parses temperature, gyro and accel") {
    LsmRig r;
    REQUIRE(r.drv.init(Lsm6dsox::Config{}) == Lsm6dsox::Error::None);
    r.chip.set_data(-512, {1000, -1000, 32767}, {0, -32768, 8197});
    Lsm6dsox::Sample s{};
    REQUIRE(r.drv.read(77, s) == Lsm6dsox::Error::None);
    CHECK(s.t_us == 77);
    CHECK(s.temp_c == Approx(23.0f));  // 25 C - 512 / 256
    CHECK(s.gyro_raw[1] == -1000);
    CHECK(s.gyro_rps[0] == Approx(1000 * 17.5e-3f * kDegToRad));
    CHECK(s.gyro_raw[2] == 32767);
    CHECK(s.accel_raw[1] == -32768);
    CHECK(s.accel_mps2[2] == Approx(8197 * 0.122e-3f * kG));  // ~1 g
    r.bus.fail_transfer(0, bsp::i2c::Status::ArbitrationLost);
    CHECK(r.drv.read(78, s) == Lsm6dsox::Error::Bus);
    CHECK(r.drv.last_bus_status() == bsp::i2c::Status::ArbitrationLost);
}

TEST_CASE("LIS3MDL: init finds the chip and configures 80 Hz ultra-high performance, +-4 gauss") {
    LisRig r;
    REQUIRE(r.drv.init() == Lis3mdl::Error::None);
    CHECK(r.drv.address() == 0x1C);
    CHECK(r.chip.reg(0x20) == 0x7C);
    CHECK(r.chip.reg(0x21) == 0x00);
    CHECK(r.chip.reg(0x23) == 0x0C);
    CHECK(r.chip.reg(0x24) == 0x40);
    CHECK(r.chip.reg(0x22) == 0x00);
    CHECK(r.bus.log().back().reg == 0x22);  // continuous mode last
    CHECK(r.drv.address_flips() == 0);
}

TEST_CASE("LIS3MDL: SA1 high, missing, or another chip") {
    SECTION("at 0x1E") {
        LisRig r;
        r.low.enabled = false;
        r.high.enabled = true;
        CHECK(r.drv.init() == Lis3mdl::Error::None);
        CHECK(r.drv.address() == 0x1E);
    }
    SECTION("nothing there") {
        LisRig r;
        r.low.enabled = false;
        CHECK(r.drv.init() == Lis3mdl::Error::NotFound);
        CHECK(r.drv.error() == Lis3mdl::Error::NotFound);
    }
    SECTION("another chip") {
        LisRig r;
        r.chip.set_who_am_i(0x40);
        CHECK(r.drv.init() == Lis3mdl::Error::WrongId);
    }
    SECTION("WHO_AM_I read fails") {
        LisRig r;
        r.bus.fail_transfer(0, bsp::i2c::Status::Timeout);
        CHECK(r.drv.init() == Lis3mdl::Error::Bus);
    }
    SECTION("a configuration write fails") {
        LisRig r;
        r.bus.fail_transfer(1, bsp::i2c::Status::Timeout);
        CHECK(r.drv.init() == Lis3mdl::Error::Bus);
    }
    for (const auto e : {Lis3mdl::Error::None, Lis3mdl::Error::Bus, Lis3mdl::Error::WrongId, Lis3mdl::Error::NotFound}) {
        CHECK(std::string(Lis3mdl::to_string(e)) != "?");
    }
}

TEST_CASE("LIS3MDL: read uses auto-increment and reports new samples and overruns") {
    LisRig r;
    REQUIRE(r.drv.init() == Lis3mdl::Error::None);
    Lis3mdl::Sample m{};
    r.chip.set_data({684, -6842, 100}, false);
    CHECK_FALSE(r.drv.read(1, m));
    CHECK(r.drv.error() == Lis3mdl::Error::None);
    r.chip.set_data({684, -6842, 100}, true, true);
    REQUIRE(r.drv.read(2, m));
    CHECK(m.t_us == 2);
    CHECK(m.overrun);
    CHECK(m.mag_raw[1] == -6842);
    CHECK(m.mag_uT[1] == Approx(-100.0f));  // 1 gauss
    CHECK(m.mag_uT[0] == Approx(10.0f).epsilon(1e-3));
    // Without the auto-increment bit the chip would return STATUS seven times.
    CHECK((r.bus.log().back().reg & 0x80) != 0);
    r.bus.fail_transfer(0, bsp::i2c::Status::Timeout);
    CHECK_FALSE(r.drv.read(3, m));
    CHECK(r.drv.error() == Lis3mdl::Error::Bus);
}

TEST_CASE("LIS3MDL: with SA1 floating the driver follows the address") {
    LisRig r;
    REQUIRE(r.drv.init() == Lis3mdl::Error::None);
    Lis3mdl::Sample m{};
    r.chip.set_data({1, 2, 3});
    // The chip moves to 0x1E: the read retries there once.
    r.low.enabled = false;
    r.high.enabled = true;
    REQUIRE(r.drv.read(1, m));
    CHECK(r.drv.address() == 0x1E);
    CHECK(r.drv.address_flips() == 1);
    // And back.
    r.low.enabled = true;
    r.high.enabled = false;
    REQUIRE(r.drv.read(2, m));
    CHECK(r.drv.address() == 0x1C);
    CHECK(r.drv.address_flips() == 2);
    // Gone from both: an error, not an endless retry.
    r.low.enabled = false;
    CHECK_FALSE(r.drv.read(3, m));
    CHECK(r.drv.error() == Lis3mdl::Error::Bus);
    CHECK(r.drv.last_bus_status() == bsp::i2c::Status::Nack);
}
