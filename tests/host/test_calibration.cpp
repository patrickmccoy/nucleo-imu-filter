// The calibration models applied on the board (src/calibration.hpp) and the generated
// calibration data (src/calibration_data.hpp).

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "calibration.hpp"
#include "calibration_data.hpp"

using Catch::Approx;
using cal::Vec3;

TEST_CASE("accelerometer model: subtract the bias, then scale") {
    cal::AccelCalibration a;
    a.bias = {0.1f, -0.2f, 0.3f};
    a.scale = {1.01f, 0.99f, 1.02f};
    const Vec3 out = a.apply({1.1f, -0.2f, -9.5f});
    CHECK(out[0] == Approx(1.01f * 1.0f));
    CHECK(out[1] == Approx(0.0f).margin(1e-6));
    CHECK(out[2] == Approx(1.02f * -9.8f));
    // The default is the identity.
    const Vec3 same = cal::AccelCalibration{}.apply({1.0f, 2.0f, 3.0f});
    CHECK(same == Vec3{1.0f, 2.0f, 3.0f});
}

TEST_CASE("magnetometer model: subtract hard iron, then multiply by the soft-iron matrix") {
    cal::MagCalibration m;
    m.hard_iron = {10.0f, -20.0f, 30.0f};
    m.soft_iron = {Vec3{1.0f, 0.5f, 0.0f}, Vec3{0.0f, 2.0f, 0.0f}, Vec3{0.0f, 0.0f, -1.0f}};
    const Vec3 out = m.apply({11.0f, -18.0f, 33.0f});  // d = (1, 2, 3)
    CHECK(out[0] == Approx(1.0f + 1.0f));
    CHECK(out[1] == Approx(4.0f));
    CHECK(out[2] == Approx(-3.0f));
}

TEST_CASE("rotate multiplies a row-major matrix by a vector") {
    const cal::Mat3 r{Vec3{0.0f, -1.0f, 0.0f}, Vec3{1.0f, 0.0f, 0.0f}, Vec3{0.0f, 0.0f, 1.0f}};
    CHECK(cal::rotate(r, {1.0f, 0.0f, 0.0f}) == Vec3{0.0f, 1.0f, 0.0f});
    CHECK(cal::rotate(r, {0.0f, 1.0f, 0.0f}) == Vec3{-1.0f, 0.0f, 0.0f});
}

TEST_CASE("the generated mounting rotation is a proper rotation") {
    const cal::Mat3& r = cal::kChipToBody;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            float dot = 0.0f;
            for (int k = 0; k < 3; ++k) dot += r[i][k] * r[j][k];
            CHECK(dot == Approx(i == j ? 1.0f : 0.0f).margin(1e-6));
        }
    }
    const float det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1]) -
                      r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0]) +
                      r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
    CHECK(det == Approx(1.0f));  // not a reflection
    // This board: forward is chip -Y, right chip +X, down chip +Z.
    CHECK(cal::rotate(r, {0.0f, -1.0f, 0.0f}) == Vec3{1.0f, 0.0f, 0.0f});
    CHECK(cal::rotate(r, {0.0f, 0.0f, 1.0f}) == Vec3{0.0f, 0.0f, 1.0f});
}

TEST_CASE("the generated calibration is plausible") {
    for (int i = 0; i < 3; ++i) {
        CHECK(std::fabs(cal::kAccel.bias[i]) < 0.5f);  // m/s^2
        CHECK(cal::kAccel.scale[i] == Approx(1.0f).margin(0.05));
        CHECK(std::fabs(cal::kMag.hard_iron[i]) < 200.0f);  // uT
    }
    CHECK((cal::kMag.field_uT == 0.0f || (cal::kMag.field_uT > 20.0f && cal::kMag.field_uT < 80.0f)));
}

namespace {

using Result = cal::GyroBiasEstimator::Result;

struct Noise {
    std::mt19937 rng{11};
    std::normal_distribution<float> n{0.0f, 1.0f};
    Vec3 operator()(const Vec3& mean, float sigma) {
        return {mean[0] + sigma * n(rng), mean[1] + sigma * n(rng), mean[2] + sigma * n(rng)};
    }
};

}  // namespace

TEST_CASE("gyro bias: the mean of a still window") {
    cal::GyroBiasEstimator g;
    g.start(1000);
    Noise noise;
    const Vec3 bias{0.01f, -0.012f, 0.004f};
    Result r = Result::Collecting;
    for (int i = 0; i < 1000; ++i) {
        r = g.add(noise(bias, 0.0022f), noise({0.0f, 0.0f, -9.81f}, 0.02f));
        if (i < 999) REQUIRE(r == Result::Collecting);
    }
    REQUIRE(r == Result::Done);
    for (int i = 0; i < 3; ++i) CHECK(g.bias()[i] == Approx(bias[i]).margin(3e-4));
    CHECK(g.last_gyro_std() == Approx(0.0022f).margin(5e-4));
    CHECK(g.last_accel_std() == Approx(0.02f).margin(5e-3));
}

TEST_CASE("gyro bias: a moving window is rejected, and the next window starts fresh") {
    cal::GyroBiasEstimator g;
    g.start(500);
    Noise noise;
    Result r = Result::Collecting;
    for (int i = 0; i < 500; ++i) {  // turning at up to 20 deg/s
        const float w = 0.35f * std::sin(static_cast<float>(i) * 0.05f);
        r = g.add({0.0f, 0.0f, w}, noise({0.0f, 0.0f, -9.81f}, 0.02f));
    }
    CHECK(r == Result::Moving);
    for (int i = 0; i < 500; ++i) {  // shaken: gyro quiet, accel not
        r = g.add(noise({}, 0.002f), noise({0.0f, 0.0f, -9.81f}, 0.5f));
    }
    CHECK(r == Result::Moving);
    for (int i = 0; i < 500; ++i) {
        r = g.add(noise({0.02f, 0.0f, 0.0f}, 0.002f), noise({0.0f, 0.0f, -9.81f}, 0.02f));
    }
    CHECK(r == Result::Done);
    CHECK(g.bias()[0] == Approx(0.02f).margin(5e-4));
}

TEST_CASE("gyro bias: large readings keep their precision") {
    // Sums are taken relative to the first sample, so a big constant does not swamp the noise.
    cal::GyroBiasEstimator g;
    g.start(2000);
    Noise noise;
    Result r = Result::Collecting;
    for (int i = 0; i < 2000; ++i) {
        r = g.add(noise({3.0f, -3.0f, 3.0f}, 0.002f), noise({0.0f, 0.0f, -9.81f}, 0.02f));
    }
    CHECK(r == Result::Done);
    CHECK(g.last_gyro_std() == Approx(0.002f).margin(3e-4));
    CHECK(g.bias()[1] == Approx(-3.0f).margin(2e-4));
}
