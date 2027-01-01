#include "imu2_task.hpp"

#include <cmath>

#include "board.hpp"
#include "calibration.hpp"
#include "calibration_data.hpp"
#include "console.hpp"
#include "drivers/lis3mdl.hpp"
#include "drivers/lsm6dsox.hpp"
#include "fusion_task.hpp"
#include "log_protocol.hpp"
#include "sample_check.hpp"
#include "task.h"
#include "telemetry.hpp"

namespace {

TaskHandle_t g_task = nullptr;
// +-1000 deg/s: hand motion reached 750 deg/s and clipped at +-500 (docs/imu-comparison.md).
// Measured at rest, +-1000 adds no gyro noise on either chip; +-2000 adds up to 75 % on the
// LSM6DSOX (docs/imu-noise.md).
constexpr auto kGyroRange = drivers::Lsm6dsox::GyroRange::Dps1000;
constexpr uint32_t kBitDataReady = 1U << 0;  // from the INT1 interrupt
constexpr uint32_t kBitWindow = 1U << 1;     // from the sensor task: the bus is quiet now
volatile uint32_t g_edge_us = 0;
volatile uint32_t g_window_edge_us = 0;      // the ICM-20948 edge the last window follows
volatile uint32_t g_window_period_us = 0;
volatile uint32_t g_int_glitches = 0;
uint32_t g_min_edge_spacing_us = 0;

// As for the ICM-20948: record the edge time and wake the task; edges closer than half a period
// to the last one are noise and are counted.
void on_data_ready(uint32_t t_us) {
    static uint32_t last_us = 0;
    if (t_us - last_us < g_min_edge_spacing_us) {
        g_int_glitches = g_int_glitches + 1;
        return;
    }
    last_us = t_us;
    g_edge_us = t_us;
    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(g_task, kBitDataReady, eSetBits, &woken);
    portYIELD_FROM_ISR(woken);
}

// Bus time one sample needs, with margin: the LSM6DSOX burst takes ~0.4 ms at 400 kHz, and a
// LIS3MDL poll (every 4th sample) another ~0.25 ms.
constexpr uint32_t kImuBudgetUs = 450;
constexpr uint32_t kMagBudgetUs = 300;

// True while the window the sensor task last opened still has room for this sample's transfers.
// It opens after the sensor task's own transfers for an ICM-20948 sample, and has room while the
// transfers end before that sample's next edge.
bool window_has_room(uint32_t budget_us) {
    const uint32_t since = bsp::timer::micros() - g_window_edge_us;
    return since + budget_us < g_window_period_us;
}

// True when the sensor task has not opened a window for over two ICM-20948 periods: it is not
// sampling (no data-ready edges, or bus errors), so there are no windows to wait for.
bool windows_stopped() {
    return bsp::timer::micros() - g_window_edge_us > 2 * g_window_period_us;
}

// Waits for room in a bus window, judged by the clock, so a sample that arrives inside an open
// window is read at once; otherwise until the next window opens (at most about one ICM-20948
// period). Reads at once when the windows have stopped, so the second IMU keeps going when the
// ICM-20948 doesn't.
void wait_for_bus_window(uint32_t budget_us) {
    for (int wakes = 0; wakes < 8; ++wakes) {
        if (window_has_room(budget_us) || windows_stopped()) {
            return;
        }
        uint32_t bits = 0;
        // Wake in time to notice the windows stopping (the period is under 5 ms).
        const uint32_t wait_us = 2 * g_window_period_us + 500;
        if (xTaskNotifyWait(kBitWindow, kBitWindow, &bits, pdMS_TO_TICKS((wait_us + 999) / 1000)) == pdFALSE &&
            windows_stopped()) {
            return;
        }
    }
}

double d(float x) { return static_cast<double>(x); }

constexpr float kRadToDeg = 180.0f / 3.14159265358979f;
constexpr uint32_t kStatsPeriodUs = 1'000'000;
constexpr uint32_t kMaxConsecutiveErrors = 10;
// The LIS3MDL measures at 80 Hz; polling every 4th sample (104 Hz at 416 Hz) sees each measurement
// once, at most 9.6 ms late.
constexpr uint32_t kMagPollDivider = 4;
constexpr float kGyroBiasWindowS = 2.0f;
// If the board is not still long enough for a gyro bias by then, the filters start without one
// (it is applied when it comes in; the filters estimate the rest).
constexpr uint32_t kGyroBiasWaitUs = 10'000'000;

struct Stats {
    uint32_t samples = 0;
    uint32_t mag_samples = 0;
    uint32_t missed = 0;
    uint32_t bus_errors = 0;
    uint32_t rejected = 0;
    uint32_t mag_overruns = 0;
    uint32_t read_cycles_sum = 0;
    uint32_t read_cycles_max = 0;
    uint32_t dt_min_us = UINT32_MAX;
    uint32_t dt_max_us = 0;
};

void send_info(const drivers::Lsm6dsox& imu, bool mag_ok, const cal::Vec3& bias, bool bias_valid) {
    logproto::Info2Payload p{};
    p.imu_id = logproto::kImuIdLsm6dsox;
    p.mag_id = mag_ok ? logproto::kMagIdLis3mdl : 0;
    p.gyro_bias_valid = bias_valid ? 1 : 0;
    p.imu_rate_hz = imu.output_rate_hz();
    p.mag_rate_hz = drivers::Lis3mdl::kRateHz;
    p.accel_scale = imu.accel_scale();
    p.gyro_scale = imu.gyro_scale();
    p.mag_scale = drivers::Lis3mdl::kMagScale;
    p.temp_scale = drivers::Lsm6dsox::kTempScale;
    p.temp_offset = drivers::Lsm6dsox::kTempOffset;
    for (int i = 0; i < 3; ++i) {
        p.gyro_bias[i] = bias[i];
    }
    (void)telemetry::send(logproto::FrameType::Info2, &p, sizeof p);
}

void init_lsm_until_ok(drivers::Lsm6dsox& imu, const drivers::Lsm6dsox::Config& cfg) {
    for (;;) {
        const auto err = imu.init(cfg);
        if (err == drivers::Lsm6dsox::Error::None) {
            return;
        }
        console::print("LSM6DSOX init failed: %s (I2C: %s); retrying in 1 s\n", drivers::Lsm6dsox::to_string(err),
                       bsp::i2c::to_string(imu.last_bus_status()));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

}  // namespace

void imu2_bus_window(uint32_t icm_edge_us, uint32_t icm_period_us) {
    if (g_task == nullptr) {
        return;
    }
    g_window_edge_us = icm_edge_us;
    g_window_period_us = icm_period_us;
    xTaskNotify(g_task, kBitWindow, eSetBits);
}

void imu2_task(void*) {
    g_task = xTaskGetCurrentTaskHandle();
    vTaskDelay(pdMS_TO_TICKS(500));  // let the sensor task bring up the bus and the ICM-20948 first

    drivers::Lsm6dsox imu;
    drivers::Lsm6dsox::Config cfg{};
    cfg.gyro_range = kGyroRange;
    if (!bsp::i2c::probe(cfg.address)) {
        console::print("LSM6DSOX: nothing at 0x%02X; second IMU off\n", cfg.address);
        vTaskDelete(nullptr);
    }
    init_lsm_until_ok(imu, cfg);
    drivers::Lis3mdl mag;
    const auto mag_err = mag.init();
    const bool mag_ok = mag_err == drivers::Lis3mdl::Error::None;
    console::print("LSM6DSOX ready at 0x%02X: %.0f Hz, +-4 g, +-1000 dps, data-ready on INT1 (D6)\n", cfg.address,
                   d(imu.output_rate_hz()));
    if (mag_ok) {
        console::print("LIS3MDL ready at 0x%02X: %.0f Hz, +-4 gauss, polled\n", mag.address(),
                       d(drivers::Lis3mdl::kRateHz));
    } else {
        console::print("LIS3MDL: %s (I2C: %s); running without it\n", drivers::Lis3mdl::to_string(mag_err),
                       bsp::i2c::to_string(mag.last_bus_status()));
    }

    g_min_edge_spacing_us = static_cast<uint32_t>(0.5e6f / imu.output_rate_hz());
    bsp::imu2_int::init(on_data_ready);
    bsp::imu2_int::enable(true);

    cal::GyroBiasEstimator bias_est;
    bias_est.start(static_cast<uint32_t>(imu.output_rate_hz() * kGyroBiasWindowS));
    cal::Vec3 bias{};
    bool bias_valid = false;
    bool feeding = false;  // samples go to the filters (if they are on this IMU)
    bool have_first = false;
    uint32_t first_us = 0;

    drivers::Lsm6dsox::Sample s{};
    sample_check::SpikeFilter spikes;
    drivers::Lis3mdl::Sample m{};
    bool have_mag = false;
    Stats st;
    uint32_t stats_start_us = bsp::timer::micros();
    uint32_t last_t_us = 0;
    bool have_last = false;
    bool was_logging = false;
    uint32_t consecutive_errors = 0;
    uint32_t glitches_reported = 0;
    uint32_t flips_reported = 0;

    for (;;) {
        uint32_t bits = 0;
        if (xTaskNotifyWait(0, kBitDataReady, &bits, pdMS_TO_TICKS(100)) == pdFALSE) {
            console::print("no LSM6DSOX data-ready interrupt for 100 ms: check INT1 -> D6 (PB10)\n");
            have_last = false;
            spikes.reset();
            continue;
        }
        if (!(bits & kBitDataReady)) {
            continue;  // a stale window
        }
        const bool poll_mag = mag_ok && (st.samples + 1) % kMagPollDivider == 0;
        wait_for_bus_window(poll_mag ? kImuBudgetUs + kMagBudgetUs : kImuBudgetUs);
        // The newest sample: if another arrived while waiting, the older one is gone (BDU keeps
        // the newer pair whole) and counts as missed.
        const uint32_t t_us = g_edge_us;
        if (have_last) {
            if (t_us == last_t_us) {
                continue;  // already read (its edge bit was still pending)
            }
            const float periods = static_cast<float>(t_us - last_t_us) * imu.output_rate_hz() * 1e-6f;
            st.missed += periods > 1.5f ? static_cast<uint32_t>(periods + 0.5f) - 1 : 0;
        }

        const uint32_t c0 = bsp::cycles::now();
        const auto err = imu.read(t_us, s);
        const uint32_t c = bsp::cycles::now() - c0;
        if (err != drivers::Lsm6dsox::Error::None) {
            ++st.bus_errors;
            if (++consecutive_errors >= kMaxConsecutiveErrors) {
                console::print("LSM6DSOX: %lu read errors in a row (I2C: %s); re-initialising\n",
                               static_cast<unsigned long>(consecutive_errors),
                               bsp::i2c::to_string(imu.last_bus_status()));
                bsp::imu2_int::enable(false);
                (void)bsp::i2c::recover();
                init_lsm_until_ok(imu, cfg);
                bsp::imu2_int::enable(true);
                consecutive_errors = 0;
                have_last = false;
                spikes.reset();
            }
            continue;
        }
        consecutive_errors = 0;
        if (!sample_check::accepted(spikes.check(s.accel_mps2, s.gyro_rps, s.temp_c))) {
            ++st.rejected;
            continue;
        }
        ++st.samples;
        st.read_cycles_sum += c;
        st.read_cycles_max = c > st.read_cycles_max ? c : st.read_cycles_max;
        if (have_last) {
            const uint32_t dt = t_us - last_t_us;
            st.dt_min_us = dt < st.dt_min_us ? dt : st.dt_min_us;
            st.dt_max_us = dt > st.dt_max_us ? dt : st.dt_max_us;
        }
        last_t_us = t_us;
        have_last = true;

        // Windows repeat until one is still; then the bias is kept.
        if (!bias_valid && bias_est.add(s.gyro_rps, s.accel_mps2) == cal::GyroBiasEstimator::Result::Done) {
            bias = bias_est.bias();
            bias_valid = true;
            console::print("LSM6DSOX gyro bias: %.3f %.3f %.3f dps\n", d(bias[0] * kRadToDeg), d(bias[1] * kRadToDeg),
                           d(bias[2] * kRadToDeg));
        }
        if (!have_first) {
            have_first = true;
            first_us = t_us;
        }
        if (!feeding && (bias_valid || t_us - first_us >= kGyroBiasWaitUs)) {
            feeding = true;
            if (!bias_valid) {
                console::print("LSM6DSOX gyro bias: board not still for %lu s; filters start without one\n",
                               static_cast<unsigned long>(kGyroBiasWaitUs / 1'000'000));
            }
        }

        bool mag_new = false;
        if (poll_mag) {
            mag_new = mag.read(t_us, m);
            if (mag_new) {
                have_mag = true;
                ++st.mag_samples;
                st.mag_overruns += m.overrun ? 1 : 0;
            } else if (mag.error() != drivers::Lis3mdl::Error::None) {
                ++st.bus_errors;
            }
        }

        // Calibrated and in the body frame (forward, right, down), as for the ICM-20948. The LIS3MDL
        // shares the LSM6DSOX's axes and mounting.
        const cal::Vec3 acc_b = cal::rotate(cal::kChipToBody2, cal::kAccel2.apply(s.accel_mps2));
        const cal::Vec3 gyr_b = cal::rotate(
            cal::kChipToBody2, {s.gyro_rps[0] - bias[0], s.gyro_rps[1] - bias[1], s.gyro_rps[2] - bias[2]});
        if (feeding) {
            fusion_task::post_imu(fusion_task::Source::Lsm6dsox, t_us, acc_b, gyr_b);
            if (mag_new) {
                fusion_task::post_mag(fusion_task::Source::Lsm6dsox, m.t_us,
                                      cal::rotate(cal::kChipToBody2, cal::kMag2.apply(m.mag_uT)));
            }
        }

        const bool logging = telemetry::logging();
        if (logging && !was_logging) {
            send_info(imu, mag_ok, bias, bias_valid);
        }
        was_logging = logging;
        if (logging) {
            logproto::ImuPayload p{};
            p.t_us = s.t_us;
            for (int i = 0; i < 3; ++i) {
                p.accel[i] = s.accel_raw[i];
                p.gyro[i] = s.gyro_raw[i];
            }
            p.temp = s.temp_raw;
            (void)telemetry::send(logproto::FrameType::Imu2, &p, sizeof p);
            if (mag_new) {
                logproto::MagPayload mp{};
                mp.t_us = m.t_us;
                for (int i = 0; i < 3; ++i) {
                    mp.mag[i] = m.mag_raw[i];
                }
                mp.flags = m.overrun ? logproto::kMagFlagOverflow : 0;
                (void)telemetry::send(logproto::FrameType::Mag2, &mp, sizeof mp);
            }
        }

        if (t_us - stats_start_us >= kStatsPeriodUs) {
            const float secs = static_cast<float>(t_us - stats_start_us) * 1e-6f;
            const uint32_t glitches = g_int_glitches;
            if (logging) {
                send_info(imu, mag_ok, bias, bias_valid);
                const logproto::Stats2Payload p{t_us,          st.samples,       st.mag_samples,
                                                st.missed,     st.bus_errors,    glitches - glitches_reported,
                                                st.mag_overruns, st.rejected};
                (void)telemetry::send(logproto::FrameType::Stats2, &p, sizeof p);
            } else {
                const cal::Vec3& a = acc_b;
                const cal::Vec3& g = gyr_b;
                const cal::Vec3 mb = have_mag ? cal::rotate(cal::kChipToBody2, cal::kMag2.apply(m.mag_uT)) : cal::Vec3{};
                console::print("imu2 acc %7.3f %7.3f %7.3f |%6.3f| m/s2  gyr %6.2f %6.2f %6.2f dps  "
                               "mag %6.1f %6.1f %6.1f |%5.1f| uT  %.1f C\n",
                               d(a[0]), d(a[1]), d(a[2]), d(std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])),
                               d(g[0] * kRadToDeg), d(g[1] * kRadToDeg), d(g[2] * kRadToDeg), d(mb[0]), d(mb[1]),
                               d(mb[2]), d(std::sqrt(mb[0] * mb[0] + mb[1] * mb[1] + mb[2] * mb[2])), d(s.temp_c));
                console::print("-- imu2 %.1f Hz | mag %.1f Hz | missed %lu | bus errors %lu | rejected %lu | "
                               "mag overruns %lu | INT glitches %lu | read %lu us avg, %lu max | dt %lu..%lu us%s\n",
                               d(static_cast<float>(st.samples) / secs), d(static_cast<float>(st.mag_samples) / secs),
                               static_cast<unsigned long>(st.missed), static_cast<unsigned long>(st.bus_errors),
                               static_cast<unsigned long>(st.rejected),
                               static_cast<unsigned long>(st.mag_overruns),
                               static_cast<unsigned long>(glitches - glitches_reported),
                               static_cast<unsigned long>(bsp::cycles::to_us(st.read_cycles_sum / (st.samples ? st.samples : 1))),
                               static_cast<unsigned long>(bsp::cycles::to_us(st.read_cycles_max)),
                               static_cast<unsigned long>(st.dt_min_us == UINT32_MAX ? 0 : st.dt_min_us),
                               static_cast<unsigned long>(st.dt_max_us),
                               mag.address_flips() != flips_reported ? " | LIS3MDL address changing: SA1 not tied" : "");
            }
            glitches_reported = glitches;
            flips_reported = mag.address_flips();
            st = Stats{};
            stats_start_us = t_us;
        }
    }
}
