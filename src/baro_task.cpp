#include "baro_task.hpp"

#include <atomic>
#include <cmath>

#include "board.hpp"
#include "bus_window.hpp"
#include "console.hpp"
#include "drivers/bmp388.hpp"
#include "fusion_task.hpp"
#include "log_protocol.hpp"
#include "task.h"
#include "telemetry.hpp"

namespace baro_task {
namespace {

constexpr uint32_t kBitWindow = 1U << 0;
// The BMP388 measures at 50 Hz; polling every 10 ms sees each measurement once, at most 10 ms late
// (the sample's time is the poll's). A poll is one 7-byte read, about 0.25 ms of bus time.
constexpr uint32_t kPollPeriodMs = 10;
constexpr uint32_t kBudgetUs = 300;
constexpr uint32_t kMaxConsecutiveErrors = 10;
constexpr uint32_t kRetryMs = 5000;  // looking for a BMP388 that wasn't found
constexpr uint32_t kStatsPeriodUs = 1'000'000;

std::atomic<bool> g_present{false};
std::atomic<uint32_t> g_samples{0};
std::atomic<uint32_t> g_errors{0};

double d(float x) { return static_cast<double>(x); }

// Pressure altitude in the standard atmosphere (sea level 101325 Pa, 15 C): good for height
// differences; the absolute value moves with the weather.
float pressure_altitude_m(float p_pa) { return 44330.77f * (1.0f - std::pow(p_pa / 101325.0f, 0.190263f)); }

// For the console line: noise of the pressure altitude over the last second.
struct ConsoleStats {
    uint32_t samples = 0;
    uint32_t errors = 0;
    double alt_sum = 0;  // relative to alt_ref, to keep the squares small
    double alt_sq = 0;
    float alt_ref = 0;
    float last_p = 0;
    float last_t = 0;
};

void init_until_found(drivers::Bmp388& baro) {
    for (bool reported = false;; reported = true) {
        const auto err = baro.init();
        if (err == drivers::Bmp388::Error::None) {
            console::print("BMP388 ready at 0x%02X: %.0f Hz, pressure x8, temperature x1, IIR off\n", baro.address(),
                           d(drivers::Bmp388::kRateHz));
            g_present.store(true);
            return;
        }
        if (!reported) {
            console::print("BMP388: %s (I2C: %s); running without a barometer, looking again every %lu s\n",
                           drivers::Bmp388::to_string(err), bsp::i2c::to_string(baro.last_bus_status()),
                           static_cast<unsigned long>(kRetryMs / 1000));
        }
        vTaskDelay(pdMS_TO_TICKS(kRetryMs));
    }
}

}  // namespace

bool present() { return g_present.load(); }

Counts take_counts() { return Counts{g_samples.exchange(0), g_errors.exchange(0)}; }

void task(void*) {
    bus_window::subscribe(kBitWindow);
    drivers::Bmp388 baro;
    init_until_found(baro);

    ConsoleStats cs;
    uint32_t stats_start_us = bsp::timer::micros();
    uint32_t consecutive_errors = 0;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(kPollPeriodMs));
        bus_window::wait(kBudgetUs, kBitWindow);
        const uint32_t t_us = bsp::timer::micros();
        drivers::Bmp388::Sample b{};
        if (baro.read(t_us, b)) {
            consecutive_errors = 0;
            fusion_task::post_baro(b.t_us, b.pressure_pa, b.temp_c);
            g_samples.fetch_add(1);
            if (telemetry::logging()) {
                const logproto::BaroPayload bp{b.t_us, b.pressure_pa, b.temp_c};
                (void)telemetry::send(logproto::FrameType::Baro, &bp, sizeof bp);
            }
            const float alt = pressure_altitude_m(b.pressure_pa);
            if (cs.samples == 0) {
                cs.alt_ref = alt;
            }
            const double da = static_cast<double>(alt - cs.alt_ref);
            cs.alt_sum += da;
            cs.alt_sq += da * da;
            cs.last_p = b.pressure_pa;
            cs.last_t = b.temp_c;
            ++cs.samples;
        } else if (baro.error() != drivers::Bmp388::Error::None) {
            g_errors.fetch_add(1);
            ++cs.errors;
            if (++consecutive_errors >= kMaxConsecutiveErrors) {
                console::print("BMP388: %lu read errors in a row (%s); re-initialising\n",
                               static_cast<unsigned long>(consecutive_errors),
                               bsp::i2c::to_string(baro.last_bus_status()));
                g_present.store(false);
                init_until_found(baro);
                consecutive_errors = 0;
                wake = xTaskGetTickCount();
            }
        }

        const uint32_t now = bsp::timer::micros();
        if (now - stats_start_us >= kStatsPeriodUs) {
            const double secs = static_cast<double>(now - stats_start_us) * 1e-6;
            if (!telemetry::logging() && cs.samples > 0) {
                const double n = cs.samples;
                const double mean = cs.alt_sum / n;
                const double var = cs.alt_sq / n - mean * mean;
                console::print("-- baro %.2f Pa %.2f C | pressure altitude %.2f m | noise %.3f m | %.1f Hz | errors %lu\n",
                               d(cs.last_p), d(cs.last_t), d(cs.alt_ref + static_cast<float>(mean)),
                               var > 0 ? std::sqrt(var) : 0.0, n / secs, static_cast<unsigned long>(cs.errors));
            }
            cs = ConsoleStats{};
            stats_start_us = now;
        }
    }
}

}  // namespace baro_task
