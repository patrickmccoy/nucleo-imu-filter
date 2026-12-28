// The BMP388 driver (src/drivers/bmp388.cpp) against a register-level model of the chip.
//
// The compensation is checked two ways: calibration words chosen so that the datasheet formulas
// (section 9.1) give exact, hand-computable results, which pins down byte order, signedness and
// every scale factor; and a representative calibration, for plausible and monotonic output.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <array>
#include <cmath>
#include <string>

#include "drivers/bmp388.hpp"
#include "fakes/fake_chips.hpp"
#include "FreeRTOS.h"

using Catch::Approx;
using drivers::Bmp388;

namespace {

// NVM words in datasheet order: T1 u16, T2 u16, T3 s8, P1 s16, P2 s16, P3 s8, P4 s8, P5 u16,
// P6 u16, P7 s8, P8 s8, P9 s16, P10 s8, P11 s8 (21 bytes, little-endian).
struct Nvm {
    uint16_t t1 = 0, t2 = 0;
    int8_t t3 = 0;
    int16_t p1 = 16384, p2 = 16384;  // 2^14: zero after the datasheet's offset
    int8_t p3 = 0, p4 = 0;
    uint16_t p5 = 0, p6 = 0;
    int8_t p7 = 0, p8 = 0;
    int16_t p9 = 0;
    int8_t p10 = 0, p11 = 0;

    std::array<uint8_t, 21> bytes() const {
        std::array<uint8_t, 21> b{};
        auto w16 = [&](int i, uint16_t v) {
            b[i] = static_cast<uint8_t>(v & 0xFF);
            b[i + 1] = static_cast<uint8_t>(v >> 8);
        };
        w16(0, t1);
        w16(2, t2);
        b[4] = static_cast<uint8_t>(t3);
        w16(5, static_cast<uint16_t>(p1));
        w16(7, static_cast<uint16_t>(p2));
        b[9] = static_cast<uint8_t>(p3);
        b[10] = static_cast<uint8_t>(p4);
        w16(11, p5);
        w16(13, p6);
        b[15] = static_cast<uint8_t>(p7);
        b[16] = static_cast<uint8_t>(p8);
        w16(17, static_cast<uint16_t>(p9));
        b[19] = static_cast<uint8_t>(p10);
        b[20] = static_cast<uint8_t>(p11);
        return b;
    }
};

struct Rig {
    fake::Bus& bus = fake::Bus::instance();
    fake::Bmp388 chip;
    Bmp388 drv;
    explicit Rig(uint8_t addr = 0x77) {
        bus.reset();
        bus.attach(addr, &chip);
    }
    ~Rig() { bus.reset(); }

    // init with the given calibration, then one measurement.
    Bmp388::Sample measure(const Nvm& nvm, uint32_t press_raw, uint32_t temp_raw) {
        chip.set_calibration(nvm.bytes());
        REQUIRE(drv.init() == Bmp388::Error::None);
        chip.set_measurement(press_raw, temp_raw);
        Bmp388::Sample s{};
        REQUIRE(drv.read(7, s));
        return s;
    }
};

}  // namespace

TEST_CASE("BMP388: init finds the chip at 0x77 and configures 50 Hz, x8 pressure, IIR off") {
    Rig r;
    fake_rtos::g_delayed_ticks = 0;
    REQUIRE(r.drv.init() == Bmp388::Error::None);
    CHECK(r.drv.address() == 0x77);
    CHECK(r.chip.resets == 1);
    CHECK(fake_rtos::g_delayed_ticks >= 2);  // the reset takes 2 ms
    CHECK(r.chip.reg(fake::Bmp388::kOsr) == 0x03);
    CHECK(r.chip.reg(fake::Bmp388::kOdr) == 0x02);
    CHECK(r.chip.reg(fake::Bmp388::kConfig) == 0x00);
    CHECK(r.chip.reg(fake::Bmp388::kPwrCtrl) == 0x33);  // press + temp on, normal mode
    // The chip checks OSR/ODR when normal mode is entered: PWR_CTRL must be written last.
    int last_cfg = -1, pwr = -1;
    for (int i = 0; i < static_cast<int>(r.bus.log().size()); ++i) {
        const auto& t = r.bus.log()[i];
        if (!t.write) continue;
        if (t.reg == fake::Bmp388::kOsr || t.reg == fake::Bmp388::kOdr || t.reg == fake::Bmp388::kConfig) last_cfg = i;
        if (t.reg == fake::Bmp388::kPwrCtrl) pwr = i;
    }
    CHECK(last_cfg >= 0);
    CHECK(pwr > last_cfg);
}

TEST_CASE("BMP388: init falls back to 0x76 and reports problems") {
    SECTION("SDO low: address 0x76") {
        Rig r(0x76);
        CHECK(r.drv.init() == Bmp388::Error::None);
        CHECK(r.drv.address() == 0x76);
    }
    SECTION("no chip") {
        Rig r;
        r.bus.detach(0x77);
        CHECK(r.drv.init() == Bmp388::Error::NotFound);
        CHECK(r.drv.error() == Bmp388::Error::NotFound);
    }
    SECTION("another chip") {
        Rig r;
        r.chip.set_chip_id(0x60);  // a BME280
        CHECK(r.drv.init() == Bmp388::Error::WrongId);
    }
    SECTION("configuration rejected") {
        Rig r;
        r.chip.reject_config = true;
        CHECK(r.drv.init() == Bmp388::Error::Config);
    }
    for (const auto e : {Bmp388::Error::None, Bmp388::Error::Bus, Bmp388::Error::NotFound,
                         Bmp388::Error::WrongId, Bmp388::Error::Config}) {
        CHECK(std::string(Bmp388::to_string(e)) != "?");
    }
}

TEST_CASE("BMP388: a failed transfer at any step of init is reported") {
    int steps = 0;
    {
        Rig r;
        REQUIRE(r.drv.init() == Bmp388::Error::None);
        steps = r.bus.transfers();
    }
    REQUIRE(steps >= 8);
    for (int k = 0; k < steps; ++k) {
        Rig r;
        r.bus.fail_transfer(k, bsp::i2c::Status::BusError);
        INFO("failing transfer " << k);
        CHECK(r.drv.init() == Bmp388::Error::Bus);
        CHECK(r.drv.last_bus_status() == bsp::i2c::Status::BusError);
        CHECK(r.drv.init() == Bmp388::Error::None);
    }
}

TEST_CASE("BMP388: temperature words: T1 offset, T2 slope, T3 curvature") {
    // PAR_T1 = T1 * 2^8, PAR_T2 = T2 / 2^30, PAR_T3 = T3 / 2^48;
    // T = (raw - PAR_T1) * PAR_T2 + (raw - PAR_T1)^2 * PAR_T3.
    Nvm n;
    n.t1 = 0x6B2E;          // byte order: 0x2E then 0x6B
    n.t2 = 16384;           // 2^14 -> slope 2^-16 degrees per count
    const uint32_t zero = 0x6B2E * 256u;
    {
        Rig r;
        CHECK(r.measure(n, 0, zero).temp_c == 0.0f);
    }
    {
        Rig r;
        CHECK(r.measure(n, 0, zero + 25u * 65536u).temp_c == Approx(25.0f));
    }
    n.t3 = -1;              // -2^-48: d1 = 2^20 adds -(2^40 / 2^48) = -1/256 degree to the slope's 16
    {
        Rig r;
        CHECK(r.measure(n, 0, zero + (1u << 20)).temp_c == Approx(16.0f - 1.0f / 256.0f).epsilon(1e-6));
    }
}

TEST_CASE("BMP388: pressure words: offsets, signs and scales") {
    // Temperature 0 C (raw = PAR_T1) so only the constant-in-T terms remain:
    // P = PAR_P5 + PAR_P1 * up + PAR_P9 * up^2 + PAR_P11 * up^3.
    Nvm base;
    base.t1 = 30000;
    base.t2 = 16384;
    const uint32_t t0 = 30000u * 256u;
    SECTION("P5: 8 Pa per count") {
        Nvm n = base;
        n.p5 = 12500;
        Rig r;
        CHECK(r.measure(n, 5'000'000, t0).pressure_pa == Approx(100000.0f));
    }
    SECTION("P1: signed, offset by 2^14, / 2^20") {
        Nvm n = base;
        n.p1 = 16384 + 1024;  // PAR_P1 = 2^10 / 2^20 = 1/1024
        Rig r;
        CHECK(r.measure(n, 10u << 20, t0).pressure_pa == Approx(10240.0f));  // raw is 24 bits
        n.p1 = 16384 - 1024;  // negative
        Rig r2;
        CHECK(r2.measure(n, 10u << 20, t0).pressure_pa == Approx(-10240.0f));
    }
    SECTION("P9: signed 16-bit, / 2^48") {
        Nvm n = base;
        n.p9 = -16;  // -2^-44
        Rig r;
        CHECK(r.measure(n, 1u << 23, t0).pressure_pa == Approx(-4.0f));  // (2^23)^2 * -2^-44
    }
    SECTION("P6 and P2 scale with temperature") {
        Nvm n = base;
        n.p6 = 64;              // PAR_P6 = 1 Pa per degree
        n.p2 = 16384 + 512;     // PAR_P2 = 2^9 / 2^29 = 2^-20 per count per degree
        Rig r;
        // T = 10 C; P = 10 * 1 + up * 2^-20 * 10 with up = 2^20 -> 20 Pa.
        CHECK(r.measure(n, 1u << 20, t0 + 10u * 65536u).pressure_pa == Approx(20.0f));
    }
}

TEST_CASE("BMP388: a representative calibration gives plausible, monotonic readings") {
    // Words of the size a real chip carries; the outputs must be physically sensible.
    Nvm n;
    n.t1 = 27406;
    n.t2 = 19694;
    n.t3 = -7;
    n.p1 = 1100;
    n.p2 = 2600;
    n.p3 = 35;
    n.p4 = 2;
    n.p5 = 24450;
    n.p6 = 30900;
    n.p7 = 3;
    n.p8 = -7;
    n.p9 = 16000;
    n.p10 = 9;
    n.p11 = 18;
    Rig r;
    const Bmp388::Sample a = r.measure(n, 6'200'000, 8'400'000);
    CHECK(a.temp_c > 15.0f);
    CHECK(a.temp_c < 35.0f);
    CHECK(std::isfinite(a.pressure_pa));
    // Warmer raw temperature -> higher temperature.
    r.chip.set_measurement(6'200'000, 8'450'000);
    Bmp388::Sample b{};
    REQUIRE(r.drv.read(8, b));
    CHECK(b.temp_c > a.temp_c);
    // Pressure is a smooth, monotonic function of the raw reading over the sensor's range.
    float prev = 0.0f;
    int direction = 0;
    for (uint32_t up = 4'000'000; up <= 8'000'000; up += 250'000) {
        r.chip.set_measurement(up, 8'400'000);
        Bmp388::Sample s{};
        REQUIRE(r.drv.read(9, s));
        REQUIRE(std::isfinite(s.pressure_pa));
        if (up > 4'000'000) {
            const int d = s.pressure_pa > prev ? 1 : -1;
            if (direction == 0) direction = d;
            CHECK(d == direction);
        }
        prev = s.pressure_pa;
    }
}

TEST_CASE("BMP388: read reports new measurements and bus errors") {
    Rig r;
    Nvm n;
    n.t1 = 30000;
    n.t2 = 16384;
    n.p5 = 12500;
    r.chip.set_calibration(n.bytes());
    REQUIRE(r.drv.init() == Bmp388::Error::None);
    Bmp388::Sample s{};

    r.chip.set_measurement(1, 30000u * 256u, false);  // conversion not finished
    CHECK_FALSE(r.drv.read(1, s));
    CHECK(r.drv.error() == Bmp388::Error::None);

    r.chip.set_measurement(1, 30000u * 256u, true);
    REQUIRE(r.drv.read(2, s));
    CHECK(s.t_us == 2);
    CHECK(s.pressure_pa == Approx(100000.0f));

    r.bus.fail_transfer(0, bsp::i2c::Status::Nack);
    CHECK_FALSE(r.drv.read(3, s));
    CHECK(r.drv.error() == Bmp388::Error::Bus);
    CHECK(r.drv.last_bus_status() == bsp::i2c::Status::Nack);
    CHECK(r.drv.read(4, s));  // and recovers
    CHECK(r.drv.error() == Bmp388::Error::None);
}
