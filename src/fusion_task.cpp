#include "fusion_task.hpp"

#include "board.hpp"
#include "calibration_data.hpp"
#include "console.hpp"
#include "fusion/altitude/vertical_kf.hpp"
#include "fusion/attitude/mahony.hpp"
#include "fusion/attitude/mekf.hpp"
#include "log_protocol.hpp"
#include "queue.h"
#include "task.h"
#include "telemetry.hpp"

namespace fusion_task {
namespace {

struct Input {
    enum class Kind : uint8_t { Imu, Mag, Baro };
    Kind kind;
    uint32_t t_us;
    float v[6];  // Imu: accel, gyro; Mag: field; Baro: pressure, temperature
};

constexpr UBaseType_t kQueueDepth = 32;  // ~60 ms of input; the task needs ~60 us per IMU sample
QueueHandle_t g_queue = nullptr;
volatile uint32_t g_dropped = 0;

constexpr float kRadToDeg = 180.0f / 3.14159265358979f;
constexpr uint32_t kStatsPeriodUs = 1'000'000;
constexpr uint32_t kPrintPeriodUs = 100'000;

double d(float x) { return static_cast<double>(x); }  // printf takes doubles

void post(const Input& in) {
    if (g_queue == nullptr || xQueueSend(g_queue, &in, 0) != pdPASS) {
        g_dropped = g_dropped + 1;
    }
}

// The magnetometer's calibrated field strength gates its readings (0 disables the gate).
constexpr float kMagNormUt = kSource == Source::Lsm6dsox ? cal::kMag2.field_uT : cal::kMag.field_uT;

template <typename Config>
Config with_mag_norm(Config c) {
    c.mag_norm_uT = kMagNormUt;
    return c;
}
// Static rather than on the task stack; only this task touches them.
fusion::Mahony g_mahony{with_mag_norm(fusion::Mahony::Config{})};
fusion::Mekf g_mekf{with_mag_norm(fusion::Mekf::Config{})};
// Height and vertical speed, on the MEKF's attitude (the replays showed Mahony's tilt error after a
// hard swing leaking into the vertical).
fusion::VerticalKf g_vkf;

struct FilterStats {
    uint32_t imu_cycles_sum = 0;
    uint32_t imu_cycles_max = 0;
    uint32_t mag_cycles_max = 0;  // the vertical filter: its barometer update
    uint32_t updates = 0;
};

uint32_t timed_max(uint32_t c0, uint32_t max) {
    const uint32_t c = bsp::cycles::now() - c0;
    return c > max ? c : max;
}

struct Step {
    fusion::Status status = fusion::Status::NotInitialized;
    uint32_t cycles = 0;
};

template <fusion::AttitudeFilter F>
Step step_imu(F& f, FilterStats& fs, const fusion::ImuSample& s) {
    Step r;
    const uint32_t c0 = bsp::cycles::now();
    r.status = f.update_imu(s);
    r.cycles = bsp::cycles::now() - c0;
    fs.imu_cycles_sum += r.cycles;
    fs.imu_cycles_max = r.cycles > fs.imu_cycles_max ? r.cycles : fs.imu_cycles_max;
    ++fs.updates;
    return r;
}

template <fusion::AttitudeFilter F>
void step_mag(F& f, FilterStats& fs, const fusion::MagSample& m) {
    const uint32_t c0 = bsp::cycles::now();
    (void)f.update_mag(m);
    fs.mag_cycles_max = timed_max(c0, fs.mag_cycles_max);
}

void print_timing(const char* name, const FilterStats& fs, const char* second) {
    console::print("-- %s: imu update %lu us avg, %lu us max; %s update %lu us max\n", name,
                   static_cast<unsigned long>(bsp::cycles::to_us(fs.imu_cycles_sum / (fs.updates ? fs.updates : 1))),
                   static_cast<unsigned long>(bsp::cycles::to_us(fs.imu_cycles_max)), second,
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

void send_attitude(logproto::FilterId filter, const fusion::AttitudeState& a, const Step& step) {
    logproto::AttitudePayload p{};
    p.filter = static_cast<uint8_t>(filter);
    p.imu = static_cast<uint8_t>(kSource);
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
    p.status = static_cast<uint8_t>(step.status);
    p.update_cycles = static_cast<uint16_t>(step.cycles > 0xFFFF ? 0xFFFF : step.cycles);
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

void send_altitude(const fusion::AltitudeState& a, const Step& step) {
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
    p.status = static_cast<uint8_t>(step.status);
    p.update_cycles = static_cast<uint16_t>(step.cycles > 0xFFFF ? 0xFFFF : step.cycles);
    (void)telemetry::send(logproto::FrameType::Altitude, &p, sizeof p);
}

fusion::Vec3 fv(const float* v) { return {v[0], v[1], v[2]}; }

}  // namespace

const char* name(Source s) { return s == Source::Lsm6dsox ? "LSM6DSOX + LIS3MDL" : "ICM-20948"; }

void post_imu(Source src, uint32_t t_us, const cal::Vec3& a, const cal::Vec3& g) {
    if (src == kSource) {
        post(Input{Input::Kind::Imu, t_us, {a[0], a[1], a[2], g[0], g[1], g[2]}});
    }
}

void post_mag(Source src, uint32_t t_us, const cal::Vec3& m) {
    if (src == kSource) {
        post(Input{Input::Kind::Mag, t_us, {m[0], m[1], m[2], 0, 0, 0}});
    }
}

void post_baro(uint32_t t_us, float pressure_pa, float temp_c) {
    post(Input{Input::Kind::Baro, t_us, {pressure_pa, temp_c, 0, 0, 0, 0}});
}

void task(void*) {
    g_queue = xQueueCreate(kQueueDepth, sizeof(Input));
    configASSERT(g_queue != nullptr);
    console::print("filters on the %s\n", name(kSource));

    FilterStats fst_mahony;
    FilterStats fst_mekf;
    FilterStats fst_vkf;
    Step mahony_step;
    Step mekf_step;
    Step vkf_step;
    uint32_t stats_start_us = 0;
    uint32_t last_log_us = 0;
    uint32_t last_print_us = 0;
    uint32_t dropped_reported = 0;
    bool started = false;
    bool have_baro = false;

    for (;;) {
        Input in{};
        if (xQueueReceive(g_queue, &in, portMAX_DELAY) != pdPASS) {
            continue;
        }
        if (in.kind == Input::Kind::Baro) {
            have_baro = true;
            const uint32_t c0 = bsp::cycles::now();
            (void)g_vkf.update_baro(fusion::BaroSample{in.t_us, in.v[0], in.v[1]});
            fst_vkf.mag_cycles_max = timed_max(c0, fst_vkf.mag_cycles_max);
            continue;
        }
        if (in.kind == Input::Kind::Mag) {
            const fusion::MagSample m{in.t_us, fv(in.v)};
            step_mag(g_mahony, fst_mahony, m);
            step_mag(g_mekf, fst_mekf, m);
            continue;
        }

        // An IMU sample: both attitude filters, then the vertical filter on the MEKF's attitude.
        const uint32_t t_us = in.t_us;
        if (!started) {
            started = true;
            stats_start_us = last_log_us = last_print_us = t_us;
        }
        const fusion::ImuSample s{t_us, fv(in.v), fv(in.v + 3)};
        mahony_step = step_imu(g_mahony, fst_mahony, s);
        mekf_step = step_imu(g_mekf, fst_mekf, s);
        const fusion::AttitudeState att = g_mahony.state();
        const fusion::AttitudeState att_mekf = g_mekf.state();
        if (att_mekf.initialized) {
            const uint32_t c0 = bsp::cycles::now();
            vkf_step.status = g_vkf.update_imu(s, att_mekf.q_nb);
            vkf_step.cycles = bsp::cycles::now() - c0;
            fst_vkf.imu_cycles_sum += vkf_step.cycles;
            fst_vkf.imu_cycles_max = vkf_step.cycles > fst_vkf.imu_cycles_max ? vkf_step.cycles : fst_vkf.imu_cycles_max;
            ++fst_vkf.updates;
        }
        const fusion::AltitudeState alt = g_vkf.state();

        const bool logging = telemetry::logging();
        if (logging) {
            if (t_us - last_log_us >= logproto::kAttitudeLogPeriodUs) {
                last_log_us = t_us;
                send_attitude(logproto::FilterId::Mahony, att, mahony_step);
                send_attitude(logproto::FilterId::Mekf, att_mekf, mekf_step);
                if (alt.initialized) {
                    send_altitude(alt, vkf_step);
                }
            }
        } else if (t_us - last_print_us >= kPrintPeriodUs) {
            last_print_us = t_us;
            if (att.initialized) {
                print_attitude("mahony", att);
                print_attitude("mekf", att_mekf);
                if (have_baro) {
                    print_altitude(alt);
                }
            } else {
                console::print("att waiting (%s)\n", fusion::to_string(mahony_step.status));
            }
        }

        if (t_us - stats_start_us >= kStatsPeriodUs) {
            const uint32_t dropped = g_dropped;
            if (!logging) {
                print_timing("mahony", fst_mahony, "mag");
                print_timing("mekf", fst_mekf, "mag");
                if (fst_vkf.updates > 0) {
                    print_timing("vertical", fst_vkf, "baro");
                }
                console::print("-- filters on the %s | %lu IMU samples | queue %lu waiting, %lu dropped\n",
                               name(kSource), static_cast<unsigned long>(fst_mekf.updates),
                               static_cast<unsigned long>(kQueueDepth - uxQueueSpacesAvailable(g_queue)),
                               static_cast<unsigned long>(dropped - dropped_reported));
            }
            dropped_reported = dropped;
            fst_mahony = FilterStats{};
            fst_mekf = FilterStats{};
            fst_vkf = FilterStats{};
            stats_start_us = t_us;
        }
    }
}

}  // namespace fusion_task
