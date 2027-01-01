#include "sensor_task.hpp"

#include <atomic>
#include <cmath>

#include "board.hpp"
#include "calibration.hpp"
#include "calibration_data.hpp"
#include "console.hpp"
#include "drivers/bmp388.hpp"
#include "drivers/icm20948.hpp"
#include "fusion_task.hpp"
#include "imu2_task.hpp"
#include "log_protocol.hpp"
#include "sample_check.hpp"
#include "task.h"
#include "telemetry.hpp"

namespace {

TaskHandle_t g_task = nullptr;
bool g_baro_ok = false;  // BMP388 found and configured
volatile uint32_t g_edge_us = 0;      // written by the ISR, read by the task
volatile uint32_t g_int_glitches = 0;  // edges rejected by the ISR
uint32_t g_min_edge_spacing_us = 0;    // set before the interrupt is enabled
std::atomic<bool> g_gyro_cal_requested{false};

// Data-ready ISR callback: record the edge time, wake the task. The notification value counts
// edges, so the task can tell when it fell behind by a sample or more.
// Edges closer than half a sample period to the last one are noise, typically I2C traffic
// coupling into the INT wire during its 50 us pulse; they are counted and ignored.
void on_data_ready(uint32_t t_us) {
    static uint32_t last_us = 0;
    if (t_us - last_us < g_min_edge_spacing_us) {
        g_int_glitches = g_int_glitches + 1;
        return;
    }
    last_us = t_us;
    g_edge_us = t_us;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(g_task, &woken);
    portYIELD_FROM_ISR(woken);
}

double d(float x) { return static_cast<double>(x); }  // printf takes doubles

float norm(const std::array<float, 3>& v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// I2C speed and sample rate go together: a 23-byte read takes ~2.4 ms at 100 kHz and ~0.6 ms at
// 400 kHz. 400 kHz needs stronger pull-ups than the ICM-20948 breakout has (without them every
// transfer lost arbitration): use 2.0-4.7 kOhm from SDA and SCL to 3V3. Set kFastBus = false for a
// bus that only has the breakout's own pull-ups.
constexpr bool kFastBus = true;
constexpr bsp::i2c::Speed kI2cSpeed = kFastBus ? bsp::i2c::Speed::Fast400k : bsp::i2c::Speed::Standard100k;
constexpr uint8_t kRateDivider = kFastBus ? 1 : 4;  // 562.5 Hz : 225 Hz
// +-1000 deg/s: hand motion reached 750 deg/s and clipped at +-500 (docs/imu-comparison.md).
// Measured at rest, +-1000 adds no gyro noise on either chip; +-2000 adds up to 75 % on the
// LSM6DSOX (docs/imu-noise.md).
constexpr auto kGyroRange = drivers::Icm20948::GyroRange::Dps1000;

constexpr float kRadToDeg = 180.0f / 3.14159265358979f;
constexpr uint32_t kStatsPeriodUs = 1'000'000;
constexpr uint32_t kMaxConsecutiveErrors = 10;
constexpr uint32_t kSilentWaitsBeforeReinit = 10;  // 1 s without data-ready: reset the ICM-20948
constexpr float kLowRateFraction = 0.9f;  // under 90 % of the samples due in a second: reset it too
constexpr float kGyroBiasWindowS = 2.0f;
constexpr uint32_t kGyroBiasMaxTries = 5;   // windows before giving up (10 s)
constexpr float kMagRateWarnHz = 110.0f;    // the AK09916 runs at 100 Hz; more means torn reads
// The BMP388 measures at 50 Hz; polling every 9th IMU sample (62.5 Hz at 562.5 Hz) sees each
// measurement once, at most 16 ms late. A poll costs about 0.25 ms of bus time.
constexpr uint32_t kBaroPollDivider = 9;
constexpr uint32_t kBaroMaxConsecutiveErrors = 10;

// Pressure altitude in the standard atmosphere (sea level 101325 Pa, 15 C): good for height
// differences; the absolute value moves with the weather.
float pressure_altitude_m(float p_pa) { return 44330.77f * (1.0f - std::pow(p_pa / 101325.0f, 0.190263f)); }

struct BaroStats {
    uint32_t samples = 0;
    uint32_t errors = 0;
    double alt_sum = 0;   // relative to alt_ref, to keep the squares small
    double alt_sq = 0;
    float alt_ref = 0;
    float last_p = 0;
    float last_t = 0;
};

struct Stats {
    uint32_t samples = 0;
    uint32_t mag_samples = 0;
    uint32_t missed = 0;
    uint32_t bus_errors = 0;
    uint32_t rejected = 0;  // read, but implausible (sample_check, or corrupt status bytes)
    uint32_t mag_overflows = 0;
    uint32_t read_cycles_sum = 0;
    uint32_t read_cycles_max = 0;
    uint32_t dt_min_us = UINT32_MAX;
    uint32_t dt_max_us = 0;
};

// Gyro bias, measured at rest at boot and on request.
struct GyroBias {
    cal::GyroBiasEstimator estimator;
    cal::Vec3 bias{};
    bool valid = false;
    bool measuring = false;
    uint32_t tries = 0;

    void start(float rate_hz) {
        estimator.start(static_cast<uint32_t>(rate_hz * kGyroBiasWindowS));
        measuring = true;
        tries = 0;
        console::print("gyro bias: measuring, keep the board still for %.0f s\n", d(kGyroBiasWindowS));
    }

    void add(const cal::Vec3& gyro, const cal::Vec3& accel) {
        const auto r = estimator.add(gyro, accel);
        if (r == cal::GyroBiasEstimator::Result::Collecting) {
            return;
        }
        if (r == cal::GyroBiasEstimator::Result::Done) {
            bias = estimator.bias();
            valid = true;
            measuring = false;
            console::print("gyro bias: %.3f %.3f %.3f dps (noise %.3f dps, %.3f m/s2)\n", d(bias[0] * kRadToDeg),
                           d(bias[1] * kRadToDeg), d(bias[2] * kRadToDeg), d(estimator.last_gyro_std() * kRadToDeg),
                           d(estimator.last_accel_std()));
            return;
        }
        console::print("gyro bias: board is moving (%.2f dps, %.3f m/s2 spread); keep it still\n",
                       d(estimator.last_gyro_std() * kRadToDeg), d(estimator.last_accel_std()));
        if (++tries >= kGyroBiasMaxTries) {
            measuring = false;
            console::print("gyro bias: gave up; %s. Send 'cal gyro' when the board is still\n",
                           valid ? "keeping the previous bias" : "using zero bias");
        }
    }
};

cal::Vec3 sub(const cal::Vec3& a, const cal::Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }



void send_info(const drivers::Icm20948& imu, const GyroBias& gb) {
    logproto::InfoPayload p{};
    p.version = logproto::kProtocolVersion;
    p.imu_id = logproto::kImuIdIcm20948;
    p.baro_id = g_baro_ok ? logproto::kBaroIdBmp388 : logproto::kBaroIdNone;
    p.gyro_bias_valid = gb.valid ? 1 : 0;
    p.imu_rate_hz = imu.output_rate_hz();
    p.accel_scale = imu.accel_scale();
    p.gyro_scale = imu.gyro_scale();
    p.mag_scale = drivers::Icm20948::kMagScale;
    p.temp_scale = drivers::Icm20948::kTempScale;
    p.temp_offset = drivers::Icm20948::kTempOffset;
    for (int i = 0; i < 3; ++i) {
        p.gyro_bias[i] = gb.bias[i];
    }
    (void)telemetry::send(logproto::FrameType::Info, &p, sizeof p);
}

void send_samples(const drivers::Icm20948::Sample& s) {
    logproto::ImuPayload imu{};
    imu.t_us = s.t_us;
    for (int i = 0; i < 3; ++i) {
        imu.accel[i] = s.accel_raw[i];
        imu.gyro[i] = s.gyro_raw[i];
    }
    imu.temp = s.temp_raw;
    (void)telemetry::send(logproto::FrameType::Imu, &imu, sizeof imu);
    if (s.mag_new) {
        logproto::MagPayload mag{};
        mag.t_us = s.t_us;
        for (int i = 0; i < 3; ++i) {
            mag.mag[i] = s.mag_raw[i];
        }
        mag.flags = s.mag_overflow ? logproto::kMagFlagOverflow : 0;
        (void)telemetry::send(logproto::FrameType::Mag, &mag, sizeof mag);
    }
}

drivers::Icm20948::Error init_until_ok(drivers::Icm20948& imu, const drivers::Icm20948::Config& cfg) {
    for (;;) {
        const auto err = imu.init(cfg);
        if (err == drivers::Icm20948::Error::None) {
            return err;
        }
        console::print("ICM-20948 init failed: %s (I2C: %s); retrying in 1 s\n",
                       drivers::Icm20948::to_string(err), bsp::i2c::to_string(imu.last_bus_status()));
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

}  // namespace

void request_gyro_calibration() { g_gyro_cal_requested.store(true); }

void sensor_task(void*) {
    g_task = xTaskGetCurrentTaskHandle();
    bsp::i2c::init(kI2cSpeed);

    drivers::Icm20948 imu;
    drivers::Icm20948::Config cfg{};
    cfg.rate_divider = kRateDivider;
    cfg.gyro_range = kGyroRange;
    init_until_ok(imu, cfg);
    console::print("ICM-20948 ready at 0x%02X: %.1f Hz, +-4 g, +-1000 dps, AK09916 at 100 Hz, I2C %lu kHz\n",
                   cfg.address, d(imu.output_rate_hz()),
                   static_cast<unsigned long>(static_cast<uint32_t>(kI2cSpeed) / 1000));
    console::print("calibration: accel %s, mag %s (calibration_data.hpp)\n",
                   (cal::kAccel.scale == cal::Vec3{1.0f, 1.0f, 1.0f} && cal::kAccel.bias == cal::Vec3{})
                       ? "not fitted" : "fitted",
                   cal::kMag.field_uT > 0.0f ? "fitted" : "not fitted");

    drivers::Bmp388 baro;
    const auto baro_err = baro.init();
    g_baro_ok = baro_err == drivers::Bmp388::Error::None;
    if (g_baro_ok) {
        console::print("BMP388 ready at 0x%02X: %.0f Hz, pressure x8, temperature x1, IIR off\n", baro.address(),
                       d(drivers::Bmp388::kRateHz));
    } else {
        console::print("BMP388: %s (I2C: %s); running without a barometer\n", drivers::Bmp388::to_string(baro_err),
                       bsp::i2c::to_string(baro.last_bus_status()));
    }
    uint32_t baro_consecutive_errors = 0;
    BaroStats bst;
    drivers::Bmp388::Sample baro_s{};

    g_min_edge_spacing_us = static_cast<uint32_t>(0.5e6f / imu.output_rate_hz());
    const uint32_t icm_period_us = static_cast<uint32_t>(1e6f / imu.output_rate_hz());
    bsp::imu_int::init(on_data_ready);
    bsp::imu_int::enable(true);

    drivers::Icm20948::Sample s{};
    sample_check::SpikeFilter spikes{[] {
        sample_check::Limits l;
        l.max_temp_step_c = sample_check::kIcm20948TempStepC;
        return l;
    }()};
    cal::Vec3 mag{};
    GyroBias gyro_bias;
    gyro_bias.start(imu.output_rate_hz());
    bool was_logging = false;
    bool filter_running = false;  // samples go to the filters once the boot gyro bias is in (or given up on)
    Stats st;
    uint32_t stats_start_us = bsp::timer::micros();
    uint32_t last_t_us = 0;
    bool have_last = false;
    uint32_t consecutive_errors = 0;
    uint32_t silent_waits = 0;  // 100 ms waits in a row without a data-ready pulse
    bool restart_stats = false;  // set by a re-init: start the next stats period afresh
    uint32_t rate_check_grace = 0;  // stats periods left before the rate check applies again

    for (;;) {
        const uint32_t edges = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        if (edges == 0) {
            have_last = false;
            spikes.reset();
            if (++silent_waits == 1) {
                console::print("no data-ready interrupt for 100 ms: check ICM-20948 INT -> D7 (PA8)\n");
            }
            // The chip has been seen to stop on its own after an hour or more (the breakout's
            // marginal connection): reset and reconfigure it rather than wait for ever, so a long
            // log loses a second of ICM-20948 data instead of everything after the stop.
            if (silent_waits >= kSilentWaitsBeforeReinit) {
                console::print("ICM-20948: no data-ready for %lu ms; re-initialising\n",
                               static_cast<unsigned long>(silent_waits * 100));
                bsp::imu_int::enable(false);
                bsp::i2c::init(kI2cSpeed);
                init_until_ok(imu, cfg);
                bsp::imu_int::enable(true);
                restart_stats = true;
                silent_waits = 0;
                consecutive_errors = 0;
            }
            continue;
        }
        if (silent_waits >= 1) {
            console::print("ICM-20948 data-ready back after %lu ms\n", static_cast<unsigned long>(silent_waits * 100));
        }
        silent_waits = 0;
        st.missed += edges - 1;
        const uint32_t t_us = g_edge_us;

        const uint32_t c0 = bsp::cycles::now();
        const auto err = imu.read(t_us, s);
        const uint32_t read_cycles = bsp::cycles::now() - c0;

        if (err == drivers::Icm20948::Error::BadData) {
            ++st.rejected;  // the transfer completed but was corrupted
            imu2_bus_window(t_us, icm_period_us);  // the bus is quiet all the same
            continue;
        }
        if (err != drivers::Icm20948::Error::None) {
            ++st.bus_errors;
            if (++consecutive_errors >= kMaxConsecutiveErrors) {
                console::print("ICM-20948: %lu read errors in a row (%s); re-initialising\n",
                               static_cast<unsigned long>(consecutive_errors),
                               bsp::i2c::to_string(imu.last_bus_status()));
                bsp::imu_int::enable(false);
                bsp::i2c::init(kI2cSpeed);
                init_until_ok(imu, cfg);
                bsp::imu_int::enable(true);
                restart_stats = true;
                consecutive_errors = 0;
                have_last = false;
                spikes.reset();
            }
            continue;
        }
        consecutive_errors = 0;
        // Implausible samples go nowhere: not to the log, the filters or the gyro bias estimate.
        if (!sample_check::accepted(spikes.check(s.accel_mps2, s.gyro_rps, s.temp_c))) {
            ++st.rejected;
            imu2_bus_window(t_us, icm_period_us);
            continue;
        }

        ++st.samples;
        st.read_cycles_sum += read_cycles;
        st.read_cycles_max = read_cycles > st.read_cycles_max ? read_cycles : st.read_cycles_max;
        if (have_last) {
            const uint32_t dt = t_us - last_t_us;
            st.dt_min_us = dt < st.dt_min_us ? dt : st.dt_min_us;
            st.dt_max_us = dt > st.dt_max_us ? dt : st.dt_max_us;
        }
        last_t_us = t_us;
        have_last = true;

        if (g_baro_ok && st.samples % kBaroPollDivider == 0) {
            drivers::Bmp388::Sample& b = baro_s;
            if (baro.read(t_us, b)) {
                fusion_task::post_baro(b.t_us, b.pressure_pa, b.temp_c);
                baro_consecutive_errors = 0;
                const float alt = pressure_altitude_m(b.pressure_pa);
                if (bst.samples == 0) {
                    bst.alt_ref = alt;
                }
                const double da = static_cast<double>(alt - bst.alt_ref);
                bst.alt_sum += da;
                bst.alt_sq += da * da;
                bst.last_p = b.pressure_pa;
                bst.last_t = b.temp_c;
                ++bst.samples;
                if (telemetry::logging()) {
                    const logproto::BaroPayload bp{b.t_us, b.pressure_pa, b.temp_c};
                    (void)telemetry::send(logproto::FrameType::Baro, &bp, sizeof bp);
                }
            } else if (baro.error() != drivers::Bmp388::Error::None) {
                ++bst.errors;
                if (++baro_consecutive_errors >= kBaroMaxConsecutiveErrors) {
                    console::print("BMP388: %lu read errors in a row (%s); re-initialising\n",
                                   static_cast<unsigned long>(baro_consecutive_errors),
                                   bsp::i2c::to_string(baro.last_bus_status()));
                    g_baro_ok = baro.init() == drivers::Bmp388::Error::None;
                    baro_consecutive_errors = 0;
                }
            }
        }
        // This sample's transfers are done: the second IMU may use the bus until the next edge.
        imu2_bus_window(t_us, icm_period_us);

        if (s.mag_new) {
            if (s.mag_overflow) {
                ++st.mag_overflows;
            } else {
                mag = cal::rotate(cal::kChipToBody, cal::kMag.apply(s.mag_uT));
                ++st.mag_samples;
            }
        }

        if (g_gyro_cal_requested.exchange(false)) {
            gyro_bias.start(imu.output_rate_hz());
        }
        if (gyro_bias.measuring) {
            gyro_bias.add(s.gyro_rps, s.accel_mps2);
        }

        // Calibrated, in the body frame (forward, right, down).
        const cal::Vec3 acc = cal::rotate(cal::kChipToBody, cal::kAccel.apply(s.accel_mps2));
        const cal::Vec3 gyr = cal::rotate(cal::kChipToBody, sub(s.gyro_rps, gyro_bias.bias));

        filter_running = filter_running || !gyro_bias.measuring;
        if (filter_running) {
            fusion_task::post_imu(fusion_task::Source::Icm20948, t_us, acc, gyr);
            if (s.mag_new && !s.mag_overflow) {
                fusion_task::post_mag(fusion_task::Source::Icm20948, t_us, mag);
            }
        }

        const bool logging = telemetry::logging();
        if (logging) {
            if (!was_logging) {
                send_info(imu, gyro_bias);
            }
            send_samples(s);
        }
        was_logging = logging;

        if (restart_stats) {
            stats_start_us = t_us;
            restart_stats = false;
            // The chip delivers ~15 % short for its first second or so after a reset: don't
            // count that as the slow state, or every re-init would trigger the next.
            rate_check_grace = 2;
        }
        const uint32_t elapsed_us = t_us - stats_start_us;
        if (elapsed_us >= kStatsPeriodUs) {
            const float secs = static_cast<float>(elapsed_us) * 1e-6f;
            const uint32_t glitches = g_int_glitches;
            g_int_glitches = 0;
            const float mag_hz = static_cast<float>(st.mag_samples) / secs;
            if (logging) {
                logproto::StatsPayload p{};
                p.t_us = t_us;
                p.imu_samples = st.samples;
                p.mag_samples = st.mag_samples;
                p.missed = st.missed;
                p.bus_errors = st.bus_errors;
                p.int_glitches = glitches;
                p.uart_dropped = bsp::uart::dropped_bytes();
                p.baro_samples = bst.samples;
                p.baro_errors = bst.errors;
                p.rejected = st.rejected;
                (void)telemetry::send(logproto::FrameType::Stats, &p, sizeof p);
                send_info(imu, gyro_bias);
            } else {
                console::print("acc %7.3f %7.3f %7.3f |%6.3f| m/s2  gyr %7.2f %7.2f %7.2f dps  "
                               "mag %6.1f %6.1f %6.1f |%5.1f| uT  %4.1f C\n",
                               d(acc[0]), d(acc[1]), d(acc[2]), d(norm(acc)), d(gyr[0] * kRadToDeg),
                               d(gyr[1] * kRadToDeg), d(gyr[2] * kRadToDeg), d(mag[0]), d(mag[1]), d(mag[2]),
                               d(norm(mag)), d(s.temp_c));
                console::print("-- imu %.1f Hz | mag %.1f Hz | missed %lu | bus errors %lu | rejected %lu | "
                               "mag overflow %lu | INT glitches %lu | read %lu us avg, %lu max | dt %lu..%lu us\n",
                               d(static_cast<float>(st.samples) / secs), d(static_cast<float>(st.mag_samples) / secs),
                               static_cast<unsigned long>(st.missed), static_cast<unsigned long>(st.bus_errors),
                               static_cast<unsigned long>(st.rejected),
                               static_cast<unsigned long>(st.mag_overflows), static_cast<unsigned long>(glitches),
                               static_cast<unsigned long>(bsp::cycles::to_us(st.read_cycles_sum / (st.samples ? st.samples : 1))),
                               static_cast<unsigned long>(bsp::cycles::to_us(st.read_cycles_max)),
                               static_cast<unsigned long>(st.dt_min_us == UINT32_MAX ? 0 : st.dt_min_us),
                               static_cast<unsigned long>(st.dt_max_us));
                if (g_baro_ok && bst.samples > 0) {
                    const double n = bst.samples;
                    const double mean = bst.alt_sum / n;
                    const double var = bst.alt_sq / n - mean * mean;
                    const float alt = bst.alt_ref + static_cast<float>(mean);
                    console::print("-- baro %.2f Pa %.2f C | pressure altitude %.2f m | "
                                   "noise %.3f m | %.1f Hz | errors %lu\n",
                                   d(bst.last_p), d(bst.last_t), d(alt),
                                   var > 0 ? std::sqrt(var) : 0.0, static_cast<double>(n) / static_cast<double>(secs),
                                   static_cast<unsigned long>(bst.errors));
                }
            }
            // Fewer than 90 % of the samples due: the chip has been seen to drop to a quarter of
            // its rate (every 4th data-ready pulse) amid bus errors, which a corrupted transfer
            // changing a register would explain. Reset and reconfigure it, as when it stops.
            const float due = imu.output_rate_hz() * secs;
            const bool slow = rate_check_grace == 0 && static_cast<float>(st.samples) < kLowRateFraction * due;
            // More magnetometer samples than the AK09916 makes: after hours of the marginal
            // connection, the chip was seen delivering each sample twice, 1.8 ms apart, the first
            // with only X updated (a torn copy). A clean re-init restores 100 Hz.
            const bool mag_torn = rate_check_grace == 0 && mag_hz > kMagRateWarnHz;
            rate_check_grace = rate_check_grace > 0 ? rate_check_grace - 1 : 0;
            const uint32_t got = st.samples;
            bst = BaroStats{};
            st = Stats{};
            stats_start_us = t_us;
            if (slow || mag_torn) {
                if (slow) {
                    console::print("ICM-20948: %lu of %lu samples in %.1f s; re-initialising\n",
                                   static_cast<unsigned long>(got), static_cast<unsigned long>(due), d(secs));
                } else {
                    console::print("ICM-20948: magnetometer at %.1f Hz, expected 100 Hz (torn reads); "
                                   "re-initialising\n", d(mag_hz));
                }
                bsp::imu_int::enable(false);
                bsp::i2c::init(kI2cSpeed);
                init_until_ok(imu, cfg);
                bsp::imu_int::enable(true);
                consecutive_errors = 0;
                have_last = false;
                spikes.reset();
                restart_stats = true;  // the next period starts at the first sample after the re-init
            }
        }
    }
}
