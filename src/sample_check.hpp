// Plausibility check on IMU samples, so a marginal connection cannot feed corrupt readings to the
// filters or the gyro bias estimate.
//
// A sample that read without a bus error can still be wrong: on the ICM-20948 a bad contact
// produced samples with one or two values off by up to 10 m/s^2 or 21 deg/s, at random. Two
// checks catch those without rejecting real motion:
//  - Temperature cannot move by more than max_temp_step_c between samples. The limit depends on
//    the sensor's temperature noise: clean ICM-20948 samples step by up to 0.82 C, LSM6DSOX
//    samples by 0.1 C.
//  - A step in accel or gyro larger than any seen in hand-held motion (sample to sample at
//    400-560 Hz: under 3.5 m/s^2 and 45 deg/s in 99.9% of the reference logs) is rejected as a
//    spike. A real impact can step further, but then the readings stay far from the last good
//    sample: after max_rejects_in_a_row the check accepts the sample and resynchronises, so a
//    real change costs at most that many samples.
// The driver checks what the chip itself marks as impossible (the ICM-20948's magnetometer status
// bytes); this works on the converted values, for any IMU.
#pragma once

#include <cmath>
#include <cstdint>

#include "calibration.hpp"

namespace sample_check {

struct Limits {
    float max_accel_step_mps2 = 8.0f;
    float max_gyro_step_rps = 100.0f * 3.14159265f / 180.0f;
    float max_temp_step_c = 0.5f;  // the LSM6DSOX; the ICM-20948 needs kIcm20948TempStepC
    uint32_t max_rejects_in_a_row = 3;
};

inline constexpr float kIcm20948TempStepC = 2.0f;

enum class Verdict : uint8_t {
    Accept,
    Resync,  // accepted after max_rejects_in_a_row rejections: the readings really changed
    Spike,   // accel or gyro stepped too far from the last accepted sample
    Temp,    // temperature stepped too far
};

inline bool accepted(Verdict v) { return v == Verdict::Accept || v == Verdict::Resync; }

class SpikeFilter {
public:
    explicit SpikeFilter(const Limits& limits = {}) : lim_(limits) {}

    Verdict check(const cal::Vec3& accel_mps2, const cal::Vec3& gyro_rps, float temp_c) {
        if (!finite(accel_mps2) || !finite(gyro_rps) || !std::isfinite(temp_c)) {
            return Verdict::Spike;  // never accepted, never the reference
        }
        if (!have_last_) {
            store(accel_mps2, gyro_rps, temp_c);
            return Verdict::Accept;
        }
        Verdict v = Verdict::Accept;
        if (std::fabs(temp_c - last_temp_) > lim_.max_temp_step_c) {
            v = Verdict::Temp;
        } else if (max_step(accel_mps2, last_accel_) > lim_.max_accel_step_mps2 ||
                   max_step(gyro_rps, last_gyro_) > lim_.max_gyro_step_rps) {
            v = Verdict::Spike;
        }
        if (v != Verdict::Accept) {
            if (++rejects_ <= lim_.max_rejects_in_a_row) {
                return v;
            }
            v = Verdict::Resync;
        }
        store(accel_mps2, gyro_rps, temp_c);
        return v;
    }

    // Forget the last sample, e.g. after the IMU was re-initialised or samples were lost.
    void reset() {
        have_last_ = false;
        rejects_ = 0;
    }

private:
    static bool finite(const cal::Vec3& v) {
        return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
    }
    static float max_step(const cal::Vec3& a, const cal::Vec3& b) {
        const float d0 = std::fabs(a[0] - b[0]);
        const float d1 = std::fabs(a[1] - b[1]);
        const float d2 = std::fabs(a[2] - b[2]);
        return d0 > d1 ? (d0 > d2 ? d0 : d2) : (d1 > d2 ? d1 : d2);
    }
    void store(const cal::Vec3& a, const cal::Vec3& g, float t) {
        last_accel_ = a;
        last_gyro_ = g;
        last_temp_ = t;
        have_last_ = true;
        rejects_ = 0;
    }

    Limits lim_;
    cal::Vec3 last_accel_{};
    cal::Vec3 last_gyro_{};
    float last_temp_ = 0.0f;
    bool have_last_ = false;
    uint32_t rejects_ = 0;
};

}  // namespace sample_check
