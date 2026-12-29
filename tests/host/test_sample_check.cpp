// The plausibility check on IMU samples (src/sample_check.hpp).

#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <limits>

#include "sample_check.hpp"

using sample_check::SpikeFilter;
using sample_check::Verdict;

namespace {

const cal::Vec3 kRest{0.0f, 0.0f, -9.81f};
const cal::Vec3 kNoRate{0.0f, 0.0f, 0.0f};
constexpr float kDegToRad = 3.14159265f / 180.0f;

}  // namespace

TEST_CASE("sample check: smooth motion and noise pass") {
    SpikeFilter f;
    for (int i = 0; i < 1000; ++i) {
        const float t = static_cast<float>(i) / 500.0f;
        // A hand-held swing: 30 m/s^2 and 400 deg/s peaks, steps well inside the limits.
        const cal::Vec3 a{30.0f * std::sin(6.0f * t), 0.01f * static_cast<float>(i % 3), -9.81f};
        const cal::Vec3 g{400.0f * kDegToRad * std::sin(5.0f * t), 0.0f, 0.0f};
        REQUIRE(f.check(a, g, 25.0f + 0.3f * static_cast<float>(i % 2)) == Verdict::Accept);
    }
}

TEST_CASE("sample check: an isolated spike is rejected, the next good sample accepted") {
    SpikeFilter f;
    REQUIRE(f.check(kRest, kNoRate, 25.0f) == Verdict::Accept);
    CHECK(f.check({0.0f, 9.0f, -9.81f}, kNoRate, 25.0f) == Verdict::Spike);              // accel
    CHECK(f.check(kRest, {0.0f, 0.0f, 150.0f * kDegToRad}, 25.0f) == Verdict::Spike);    // gyro
    CHECK(f.check(kRest, kNoRate, 27.0f) == Verdict::Temp);                               // temperature
    // Compared with the last accepted sample, not the rejected ones.
    CHECK(f.check({0.0f, 0.1f, -9.8f}, kNoRate, 25.1f) == Verdict::Accept);
}

TEST_CASE("sample check: a lasting change is accepted after a few samples") {
    SpikeFilter f;  // up to 3 rejections in a row
    REQUIRE(f.check(kRest, kNoRate, 25.0f) == Verdict::Accept);
    const cal::Vec3 impact{25.0f, 0.0f, -9.81f};
    CHECK(f.check(impact, kNoRate, 25.0f) == Verdict::Spike);
    CHECK(f.check(impact, kNoRate, 25.0f) == Verdict::Spike);
    CHECK(f.check(impact, kNoRate, 25.0f) == Verdict::Spike);
    CHECK(f.check(impact, kNoRate, 25.0f) == Verdict::Resync);
    // The new reading is now the reference.
    CHECK(f.check({24.0f, 0.0f, -9.81f}, kNoRate, 25.0f) == Verdict::Accept);
    CHECK(sample_check::accepted(Verdict::Resync));
    CHECK_FALSE(sample_check::accepted(Verdict::Temp));
}

TEST_CASE("sample check: limits are per sensor; reset forgets the reference") {
    sample_check::Limits icm;
    icm.max_temp_step_c = sample_check::kIcm20948TempStepC;
    SpikeFilter f{icm};
    REQUIRE(f.check(kRest, kNoRate, 25.0f) == Verdict::Accept);
    CHECK(f.check(kRest, kNoRate, 25.8f) == Verdict::Accept);  // ICM-20948 temperature noise
    CHECK(f.check(kRest, kNoRate, 28.0f) == Verdict::Temp);
    f.reset();
    CHECK(f.check({30.0f, 0.0f, 0.0f}, kNoRate, 40.0f) == Verdict::Accept);  // no reference
}

TEST_CASE("sample check: non-finite readings are never accepted or used as the reference") {
    SpikeFilter f;
    const float nan = std::numeric_limits<float>::quiet_NaN();
    CHECK(f.check({nan, 0.0f, 0.0f}, kNoRate, 25.0f) == Verdict::Spike);  // not even the first
    REQUIRE(f.check(kRest, kNoRate, 25.0f) == Verdict::Accept);
    for (int i = 0; i < 10; ++i) {
        CHECK(f.check(kRest, kNoRate, nan) == Verdict::Spike);
    }
    CHECK(f.check(kRest, kNoRate, 25.0f) == Verdict::Accept);
}
