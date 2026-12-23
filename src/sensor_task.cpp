#include "sensor_task.hpp"

#include <cmath>

#include "board.hpp"
#include "console.hpp"
#include "drivers/icm20948.hpp"
#include "task.h"

namespace {

TaskHandle_t g_task = nullptr;
volatile uint32_t g_edge_us = 0;      // written by the ISR, read by the task
volatile uint32_t g_int_glitches = 0;  // edges rejected by the ISR
uint32_t g_min_edge_spacing_us = 0;    // set before the interrupt is enabled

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

struct Stats {
    uint32_t samples = 0;
    uint32_t mag_samples = 0;
    uint32_t missed = 0;
    uint32_t bus_errors = 0;
    uint32_t mag_overflows = 0;
    uint32_t read_cycles_sum = 0;
    uint32_t read_cycles_max = 0;
    uint32_t dt_min_us = UINT32_MAX;
    uint32_t dt_max_us = 0;
};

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

    g_min_edge_spacing_us = static_cast<uint32_t>(0.5e6f / imu.output_rate_hz());
    bsp::imu_int::init(on_data_ready);
    bsp::imu_int::enable(true);

    const uint32_t print_every = static_cast<uint32_t>(imu.output_rate_hz() / 10.0f + 0.5f);  // ~10 Hz
    drivers::Icm20948::Sample s{};
    std::array<float, 3> mag{};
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
            continue;
        }
        st.missed += edges - 1;
        const uint32_t t_us = g_edge_us;

        const uint32_t c0 = bsp::cycles::now();
        const auto err = imu.read(t_us, s);
        const uint32_t read_cycles = bsp::cycles::now() - c0;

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
            }
            continue;
        }
        consecutive_errors = 0;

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

        if (s.mag_new) {
            if (s.mag_overflow) {
                ++st.mag_overflows;
            } else {
                mag = s.mag_uT;
                ++st.mag_samples;
            }
        }

        if (st.samples % print_every == 0) {
            console::print("acc %7.3f %7.3f %7.3f |%6.3f| m/s2  gyr %7.2f %7.2f %7.2f dps  "
                           "mag %6.1f %6.1f %6.1f |%5.1f| uT  %4.1f C\n",
                           d(s.accel_mps2[0]), d(s.accel_mps2[1]), d(s.accel_mps2[2]), d(norm(s.accel_mps2)),
                           d(s.gyro_rps[0] * kRadToDeg), d(s.gyro_rps[1] * kRadToDeg),
                           d(s.gyro_rps[2] * kRadToDeg), d(mag[0]), d(mag[1]), d(mag[2]), d(norm(mag)),
                           d(s.temp_c));
        }

        const uint32_t elapsed_us = t_us - stats_start_us;
        if (elapsed_us >= kStatsPeriodUs) {
            const float secs = static_cast<float>(elapsed_us) * 1e-6f;
            const uint32_t glitches = g_int_glitches;
            g_int_glitches = 0;
            console::print("-- imu %.1f Hz | mag %.1f Hz | missed %lu | bus errors %lu | mag overflow %lu | "
                           "INT glitches %lu | read %lu us avg, %lu max | dt %lu..%lu us\n",
                           d(static_cast<float>(st.samples) / secs), d(static_cast<float>(st.mag_samples) / secs),
                           static_cast<unsigned long>(st.missed), static_cast<unsigned long>(st.bus_errors),
                           static_cast<unsigned long>(st.mag_overflows), static_cast<unsigned long>(glitches),
                           static_cast<unsigned long>(bsp::cycles::to_us(st.read_cycles_sum / (st.samples ? st.samples : 1))),
                           static_cast<unsigned long>(bsp::cycles::to_us(st.read_cycles_max)),
                           static_cast<unsigned long>(st.dt_min_us == UINT32_MAX ? 0 : st.dt_min_us),
                           static_cast<unsigned long>(st.dt_max_us));
            st = Stats{};
            stats_start_us = t_us;
        }
    }
}
