#include "sensor_task.hpp"

#include <atomic>
#include <cmath>

#include "board.hpp"
#include "calibration.hpp"
#include "calibration_data.hpp"
#include "console.hpp"
#include "drivers/bmp388.hpp"
#include "drivers/icm20948.hpp"
#include "imu2_task.hpp"
#include "fusion/attitude/mahony.hpp"
#include "fusion/altitude/vertical_kf.hpp"
#include "fusion/attitude/mekf.hpp"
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

constexpr float kRadToDeg = 180.0f / 3.14159265358979f;
constexpr uint32_t kStatsPeriodUs = 1'000'000;
constexpr uint32_t kMaxConsecutiveErrors = 10;
constexpr float kGyroBiasWindowS = 2.0f;
constexpr uint32_t kGyroBiasMaxTries = 5;   // windows before giving up (10 s)
constexpr float kMagRateWarnHz = 110.0f;    // the AK09916 runs at 100 Hz; more means duplicates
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

fusion::Vec3 fv(const cal::Vec3& v) { return {v[0], v[1], v[2]}; }

// The attitude filters, run side by side on every sample so they can be compared live. Static
// rather than on the task stack; only the sensor task touches them.
template <typename Config>
Config with_mag_norm(Config c) {
    c.mag_norm_uT = cal::kMag.field_uT;  // 0 (not calibrated) disables the magnitude gate
    return c;
}
fusion::Mahony g_mahony{with_mag_norm(fusion::Mahony::Config{})};
fusion::Mekf g_mekf{with_mag_norm(fusion::Mekf::Config{})};
// Height and vertical speed, on the MEKF's attitude (the replays showed Mahony's tilt error after a
// hard swing leaking into the vertical).
fusion::VerticalKf g_vkf;

struct FilterStats {
    uint32_t imu_cycles_sum = 0;
    uint32_t imu_cycles_max = 0;
    uint32_t mag_cycles_max = 0;
    uint32_t updates = 0;
};

struct FilterStep {
    fusion::Status status = fusion::Status::NotInitialized;
    uint32_t cycles = 0;  // of the IMU update
};

// One sample through one filter, timed.
template <fusion::AttitudeFilter F>
FilterStep step_filter(F& f, FilterStats& fs, const fusion::ImuSample& imu, const fusion::MagSample* mag) {
    FilterStep r;
    const uint32_t f0 = bsp::cycles::now();
    r.status = f.update_imu(imu);
    r.cycles = bsp::cycles::now() - f0;
    fs.imu_cycles_sum += r.cycles;
    fs.imu_cycles_max = r.cycles > fs.imu_cycles_max ? r.cycles : fs.imu_cycles_max;
    ++fs.updates;
    if (mag != nullptr) {
        const uint32_t m0 = bsp::cycles::now();
        (void)f.update_mag(*mag);
        const uint32_t m_cycles = bsp::cycles::now() - m0;
        fs.mag_cycles_max = m_cycles > fs.mag_cycles_max ? m_cycles : fs.mag_cycles_max;
    }
    return r;
}

void print_filter_timing(const char* name, const FilterStats& fs) {
    console::print("-- %s: imu update %lu us avg, %lu us max; mag update %lu us max\n", name,
                   static_cast<unsigned long>(bsp::cycles::to_us(fs.imu_cycles_sum / (fs.updates ? fs.updates : 1))),
                   static_cast<unsigned long>(bsp::cycles::to_us(fs.imu_cycles_max)),
                   static_cast<unsigned long>(bsp::cycles::to_us(fs.mag_cycles_max)));
}

void print_attitude(const char* name, const fusion::AttitudeState& a) {
    const fusion::Euler e = a.q_nb.to_euler();
    console::print("att %-6s roll %7.2f pitch %7.2f yaw %7.2f deg%s | bias %6.3f %6.3f %6.3f dps", name,
                   d(e.roll * kRadToDeg), d(e.pitch * kRadToDeg), d(e.yaw * kRadToDeg),
                   a.heading_valid ? "" : " (no heading)", d(a.gyro_bias_rps.x * kRadToDeg),
                   d(a.gyro_bias_rps.y * kRadToDeg), d(a.gyro_bias_rps.z * kRadToDeg));
    if (a.tilt_sigma_rad > 0.0f) {
        console::print(" | sigma tilt %.2f heading %.2f deg\n", d(a.tilt_sigma_rad * kRadToDeg),
                       d(a.heading_sigma_rad * kRadToDeg));
    } else {
        console::print("\n");
    }
}

void send_attitude(logproto::FilterId filter, const fusion::AttitudeState& a, fusion::Status status,
                   uint32_t cycles) {
    logproto::AttitudePayload p{};
    p.filter = static_cast<uint8_t>(filter);
    p.t_us = a.t_us;
    p.q[0] = a.q_nb.w;
    p.q[1] = a.q_nb.x;
    p.q[2] = a.q_nb.y;
    p.q[3] = a.q_nb.z;
    p.gyro_bias[0] = a.gyro_bias_rps.x;
    p.gyro_bias[1] = a.gyro_bias_rps.y;
    p.gyro_bias[2] = a.gyro_bias_rps.z;
    p.flags = static_cast<uint8_t>((a.initialized ? logproto::kAttFlagInitialized : 0) |
                                   (a.heading_valid ? logproto::kAttFlagHeading : 0));
    p.status = static_cast<uint8_t>(status);
    p.update_cycles = static_cast<uint16_t>(cycles > 0xFFFF ? 0xFFFF : cycles);
    p.tilt_sigma = a.tilt_sigma_rad;
    p.heading_sigma = a.heading_sigma_rad;
    p.gyro_bias_sigma_z = a.gyro_bias_sigma_rps.z;
    (void)telemetry::send(logproto::FrameType::Attitude, &p, sizeof p);
}

void print_altitude(const fusion::AltitudeState& a) {
    if (!a.initialized) {
        console::print("alt waiting for the barometer\n");
        return;
    }
    console::print("alt height %+7.3f m  vz %+6.3f m/s | sigma %.3f m %.3f m/s | accel bias %+.4f m/s2 | "
                   "reference %+.2f m | %s\n",
                   d(a.height_m), d(a.vz_mps), d(a.height_sigma_m), d(a.vz_sigma_mps), d(a.accel_bias_mps2),
                   d(a.baro_error_m), a.at_rest ? "at rest" : "moving");
}

void send_altitude(const fusion::AltitudeState& a, fusion::Status status, uint32_t cycles) {
    logproto::AltitudePayload p{};
    p.t_us = a.t_us;
    p.height_m = a.height_m;
    p.vz_mps = a.vz_mps;
    p.accel_bias_mps2 = a.accel_bias_mps2;
    p.baro_height_m = a.baro_height_m;
    p.height_sigma_m = a.height_sigma_m;
    p.vz_sigma_mps = a.vz_sigma_mps;
    p.flags = static_cast<uint8_t>((a.initialized ? logproto::kAltFlagInitialized : 0) |
                                   (a.at_rest ? logproto::kAltFlagAtRest : 0));
    p.status = static_cast<uint8_t>(status);
    p.update_cycles = static_cast<uint16_t>(cycles > 0xFFFF ? 0xFFFF : cycles);
    (void)telemetry::send(logproto::FrameType::Altitude, &p, sizeof p);
}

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
    init_until_ok(imu, cfg);
    console::print("ICM-20948 ready at 0x%02X: %.1f Hz, +-4 g, +-500 dps, AK09916 at 100 Hz, I2C %lu kHz\n",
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
    FilterStats fst_vkf;           // imu_cycles: VerticalKf::update_imu; mag_cycles: update_baro
    drivers::Bmp388::Sample baro_s{};
    bool baro_new = false;         // a reading for the vertical filter, applied after the attitude step

    g_min_edge_spacing_us = static_cast<uint32_t>(0.5e6f / imu.output_rate_hz());
    const uint32_t icm_period_us = static_cast<uint32_t>(1e6f / imu.output_rate_hz());
    bsp::imu_int::init(on_data_ready);
    bsp::imu_int::enable(true);

    const uint32_t print_every = static_cast<uint32_t>(imu.output_rate_hz() / 10.0f + 0.5f);  // ~10 Hz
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
    bool filter_running = false;  // starts once the boot gyro bias is in (or given up on)
    FilterStats fst_mahony;
    FilterStats fst_mekf;
    Stats st;
    uint32_t stats_start_us = bsp::timer::micros();
    uint32_t last_t_us = 0;
    bool have_last = false;
    uint32_t consecutive_errors = 0;

    for (;;) {
        const uint32_t edges = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        if (edges == 0) {
            console::print("no data-ready interrupt for 100 ms: check ICM-20948 INT -> D7 (PA8)\n");
            have_last = false;
            spikes.reset();
            continue;
        }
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

        baro_new = false;
        if (g_baro_ok && st.samples % kBaroPollDivider == 0) {
            drivers::Bmp388::Sample& b = baro_s;
            if (baro.read(t_us, b)) {
                baro_new = true;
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
        FilterStep mahony_step;
        FilterStep mekf_step;
        if (filter_running) {
            const fusion::ImuSample fi{t_us, fv(acc), fv(gyr)};
            const fusion::MagSample fm{t_us, fv(mag)};
            const fusion::MagSample* fmp = (s.mag_new && !s.mag_overflow) ? &fm : nullptr;
            mahony_step = step_filter(g_mahony, fst_mahony, fi, fmp);
            mekf_step = step_filter(g_mekf, fst_mekf, fi, fmp);
        }
        const fusion::AttitudeState att = g_mahony.state();
        const fusion::AttitudeState att_mekf = g_mekf.state();

        // Vertical filter: the IMU sample on the MEKF's attitude, then the barometer reading taken
        // with it (the order fusion-replay uses, so the board and a replay agree).
        fusion::Status vkf_status = fusion::Status::NotInitialized;
        uint32_t vkf_cycles = 0;
        if (filter_running && att_mekf.initialized) {
            const uint32_t v0 = bsp::cycles::now();
            vkf_status = g_vkf.update_imu(fusion::ImuSample{t_us, fv(acc), fv(gyr)}, att_mekf.q_nb);
            vkf_cycles = bsp::cycles::now() - v0;
            fst_vkf.imu_cycles_sum += vkf_cycles;
            fst_vkf.imu_cycles_max = vkf_cycles > fst_vkf.imu_cycles_max ? vkf_cycles : fst_vkf.imu_cycles_max;
            ++fst_vkf.updates;
        }
        if (baro_new) {
            const uint32_t b0 = bsp::cycles::now();
            (void)g_vkf.update_baro(fusion::BaroSample{baro_s.t_us, baro_s.pressure_pa, baro_s.temp_c});
            const uint32_t bc = bsp::cycles::now() - b0;
            fst_vkf.mag_cycles_max = bc > fst_vkf.mag_cycles_max ? bc : fst_vkf.mag_cycles_max;
        }
        const fusion::AltitudeState alt_state = g_vkf.state();

        const bool logging = telemetry::logging();
        if (logging) {
            if (!was_logging) {
                send_info(imu, gyro_bias);
            }
            send_samples(s);
            if (filter_running && st.samples % logproto::kAttitudeLogDivider == 0) {
                send_attitude(logproto::FilterId::Mahony, att, mahony_step.status, mahony_step.cycles);
                send_attitude(logproto::FilterId::Mekf, att_mekf, mekf_step.status, mekf_step.cycles);
                if (alt_state.initialized) {
                    send_altitude(alt_state, vkf_status, vkf_cycles);
                }
            }
        } else if (st.samples % print_every == 0) {
            if (att.initialized) {
                print_attitude("mahony", att);
                print_attitude("mekf", att_mekf);
                if (g_baro_ok) {
                    print_altitude(alt_state);
                }
            } else {
                console::print("att waiting (%s)\n", fusion::to_string(mahony_step.status));
            }
        }
        was_logging = logging;

        const uint32_t elapsed_us = t_us - stats_start_us;
        if (elapsed_us >= kStatsPeriodUs) {
            const float secs = static_cast<float>(elapsed_us) * 1e-6f;
            const uint32_t glitches = g_int_glitches;
            g_int_glitches = 0;
            const float mag_hz = static_cast<float>(st.mag_samples) / secs;
            if (mag_hz > kMagRateWarnHz) {
                console::print("warning: magnetometer at %.1f Hz, expected 100 Hz (duplicate samples?)\n", d(mag_hz));
            }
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
                print_filter_timing("mahony", fst_mahony);
                print_filter_timing("mekf", fst_mekf);
                if (fst_vkf.updates > 0) {
                    console::print("-- vertical: imu update %lu us avg, %lu us max; baro update %lu us max\n",
                                   static_cast<unsigned long>(bsp::cycles::to_us(fst_vkf.imu_cycles_sum / fst_vkf.updates)),
                                   static_cast<unsigned long>(bsp::cycles::to_us(fst_vkf.imu_cycles_max)),
                                   static_cast<unsigned long>(bsp::cycles::to_us(fst_vkf.mag_cycles_max)));
                }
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
            bst = BaroStats{};
            st = Stats{};
            fst_mahony = FilterStats{};
            fst_mekf = FilterStats{};
            fst_vkf = FilterStats{};
            stats_start_us = t_us;
        }
    }
}
