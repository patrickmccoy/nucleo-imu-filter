#include "commands.hpp"

#include <cstdlib>
#include <cstring>

#include "board.hpp"
#include "console.hpp"
#include "sensor_task.hpp"
#include "stream_buffer.h"
#include "task.h"
#include "telemetry.hpp"

namespace {

StreamBufferHandle_t g_rx = nullptr;
TickType_t g_log_until = 0;   // tick at which a timed log stops
bool g_log_timed = false;

void on_rx_byte(uint8_t byte) {
    BaseType_t woken = pdFALSE;
    (void)xStreamBufferSendFromISR(g_rx, &byte, 1, &woken);  // dropped if full
    portYIELD_FROM_ISR(woken);
}

void print_help() {
    console::print("commands:\n"
                   "  log on [S] stream binary log frames, for S seconds if given (tools/imu.py record)\n"
                   "  log off    back to text output\n"
                   "  cal gyro   measure the gyro bias again (keep the board still for 2 s)\n"
                   "  help       this list\n");
}

void run(const char* line) {
    if (std::strncmp(line, "log on", 6) == 0 && (line[6] == '\0' || line[6] == ' ')) {
        // "log on S" stops by itself after S seconds, so the host never has to send anything
        // while the stream runs (the ST-LINK V2J27 stops passing host data after that).
        char* end = nullptr;
        const long secs = line[6] == ' ' ? std::strtol(line + 7, &end, 10) : 0;
        if (line[6] == ' ' && (end == line + 7 || *end != '\0' || secs <= 0 || secs > 86400)) {
            console::print("usage: log on [seconds 1..86400]\n");
            return;
        }
        g_log_timed = secs > 0;
        g_log_until = xTaskGetTickCount() + pdMS_TO_TICKS(static_cast<uint32_t>(secs) * 1000U);
        if (!telemetry::logging()) {
            console::print("log on\n");
            telemetry::set_logging(true);
        }
    } else if (std::strcmp(line, "log off") == 0) {
        g_log_timed = false;
        if (telemetry::logging()) {
            telemetry::set_logging(false);
            console::print("\nlog off\n");
        }
    } else if (std::strcmp(line, "cal gyro") == 0) {
        request_gyro_calibration();
    } else if (std::strcmp(line, "help") == 0 || std::strcmp(line, "?") == 0) {
        print_help();
    } else {
        console::print("unknown command '%s'; type help\n", line);
    }
}

}  // namespace

void command_task(void*) {
    g_rx = xStreamBufferCreate(128, 1);
    configASSERT(g_rx != nullptr);
    bsp::uart::set_rx_callback(on_rx_byte);

    char line[64];
    std::size_t len = 0;
    bool overflow = false;
    for (;;) {
        uint8_t c = 0;
        const bool got = xStreamBufferReceive(g_rx, &c, 1, pdMS_TO_TICKS(50)) == 1;
        if (g_log_timed && static_cast<int32_t>(xTaskGetTickCount() - g_log_until) >= 0) {
            g_log_timed = false;
            if (telemetry::logging()) {
                telemetry::set_logging(false);
                console::print("\nlog off (timed)\n");
            }
        }
        if (!got) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (overflow) {
                console::print("command too long\n");
            } else if (len > 0) {
                line[len] = '\0';
                run(line);
            }
            len = 0;
            overflow = false;
        } else if (c == 0x7F || c == 0x08) {  // backspace
            if (len > 0) {
                --len;
            }
        } else if (c >= 0x20 && c < 0x7F) {
            if (len < sizeof line - 1) {
                line[len++] = static_cast<char>(c);
            } else {
                overflow = true;
            }
        }
    }
}
