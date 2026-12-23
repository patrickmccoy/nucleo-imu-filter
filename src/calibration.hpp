// Sensor calibration: the models applied on the board, and the gyro bias measured at rest.
//
// Models (all in the ICM-20948 accel/gyro axes, SI units):
//   gyro   w = w_raw - b_g                 b_g measured on the board at rest (GyroBiasEstimator)
//   accel  a = S (a_raw - b_a)             S diagonal; fitted on the host from a six-position test
//   mag    m = A (m_raw - h)               A symmetric 3x3 (soft iron), h hard iron; ellipsoid fit
// The accel and mag parameters come from tools/imu.py, which writes calibration_data.hpp. After
// calibration, kChipToBody (also in calibration_data.hpp) rotates the chip axes into the body
// frame (FRD).
// These types mirror the imu-fusion design (calibration.hpp there) and move into that library
// once it exists.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>

namespace cal {

using Vec3 = std::array<float, 3>;
using Mat3 = std::array<Vec3, 3>;

struct AccelCalibration {
    Vec3 bias{0.0f, 0.0f, 0.0f};   // m/s^2
    Vec3 scale{1.0f, 1.0f, 1.0f};  // diagonal of S
    Vec3 apply(const Vec3& raw) const {
        return {scale[0] * (raw[0] - bias[0]), scale[1] * (raw[1] - bias[1]), scale[2] * (raw[2] - bias[2])};
    }
};

struct MagCalibration {
    Vec3 hard_iron{0.0f, 0.0f, 0.0f};  // uT
    Mat3 soft_iron{Vec3{1.0f, 0.0f, 0.0f}, Vec3{0.0f, 1.0f, 0.0f}, Vec3{0.0f, 0.0f, 1.0f}};
    float field_uT = 0.0f;             // field magnitude seen during the fit; 0 if not fitted
    Vec3 apply(const Vec3& raw) const {
        const Vec3 d{raw[0] - hard_iron[0], raw[1] - hard_iron[1], raw[2] - hard_iron[2]};
        Vec3 out{};
        for (int r = 0; r < 3; ++r) {
            out[r] = soft_iron[r][0] * d[0] + soft_iron[r][1] * d[1] + soft_iron[r][2] * d[2];
        }
        return out;
    }
};

// v' = M v
inline Vec3 rotate(const Mat3& m, const Vec3& v) {
    Vec3 out{};
    for (int r = 0; r < 3; ++r) {
        out[r] = m[r][0] * v[0] + m[r][1] * v[1] + m[r][2] * v[2];
    }
    return out;
}

// Averages the gyro over a window and accepts the mean as the bias only if the board stayed
// still: the spread of both gyro and accel must stay below the noise thresholds.
class GyroBiasEstimator {
public:
    // Thresholds are standard deviations per axis. The ICM-20948 at rest (DLPF ~120 Hz) shows
    // about 0.1 deg/s and 0.02 m/s^2; a board held in the hand is many times that.
    static constexpr float kMaxGyroStdRps = 0.4f * 3.14159265f / 180.0f;
    static constexpr float kMaxAccelStdMps2 = 0.06f;

    enum class Result : uint8_t { Collecting, Done, Moving };

    void start(uint32_t window_samples) {
        window_ = window_samples;
        n_ = 0;
        g_sum_ = {};
        g_sq_ = {};
        a_sum_ = {};
        a_sq_ = {};
    }

    // Feed one sample. Returns Done (bias() valid) or Moving once the window is full, then
    // starts a new window on the next call.
    Result add(const Vec3& gyro_rps, const Vec3& accel_mps2) {
        if (n_ == 0) {
            g_ref_ = gyro_rps;  // sums are taken relative to the first sample for float precision
            a_ref_ = accel_mps2;
        }
        for (int i = 0; i < 3; ++i) {
            const float g = gyro_rps[i] - g_ref_[i];
            const float a = accel_mps2[i] - a_ref_[i];
            g_sum_[i] += g;
            g_sq_[i] += g * g;
            a_sum_[i] += a;
            a_sq_[i] += a * a;
        }
        if (++n_ < window_) {
            return Result::Collecting;
        }
        const float n = static_cast<float>(n_);
        n_ = 0;
        float g_std_max = 0.0f;
        float a_std_max = 0.0f;
        for (int i = 0; i < 3; ++i) {
            const float gm = g_sum_[i] / n;
            const float am = a_sum_[i] / n;
            g_std_max = std::fmax(g_std_max, std::sqrt(std::fmax(0.0f, g_sq_[i] / n - gm * gm)));
            a_std_max = std::fmax(a_std_max, std::sqrt(std::fmax(0.0f, a_sq_[i] / n - am * am)));
            mean_[i] = g_ref_[i] + gm;
        }
        g_sum_ = {};
        g_sq_ = {};
        a_sum_ = {};
        a_sq_ = {};
        last_gyro_std_ = g_std_max;
        last_accel_std_ = a_std_max;
        return (g_std_max <= kMaxGyroStdRps && a_std_max <= kMaxAccelStdMps2) ? Result::Done : Result::Moving;
    }

    const Vec3& bias() const { return mean_; }
    float last_gyro_std() const { return last_gyro_std_; }
    float last_accel_std() const { return last_accel_std_; }

private:
    uint32_t window_ = 1;
    uint32_t n_ = 0;
    Vec3 g_ref_{}, a_ref_{};
    Vec3 g_sum_{}, g_sq_{}, a_sum_{}, a_sq_{};
    Vec3 mean_{};
    float last_gyro_std_ = 0.0f;
    float last_accel_std_ = 0.0f;
};

}  // namespace cal
