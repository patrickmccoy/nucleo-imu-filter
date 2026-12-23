#include "console.hpp"

#include <cstdarg>
#include <cstdio>

#include "board.hpp"
#include "telemetry.hpp"

namespace console {

bool print(const char* fmt, ...) {
    char buf[256];
    va_list args;
    va_start(args, fmt);
    int n = std::vsnprintf(buf, sizeof buf, fmt, args);
    va_end(args);
    if (n <= 0) {
        return n == 0;
    }
    if (static_cast<std::size_t>(n) >= sizeof buf) {
        n = sizeof buf - 1;
    }
    if (telemetry::logging()) {
        // Keep the binary stream decodable: send the text as Text frames.
        bool ok = true;
        for (int pos = 0; pos < n; pos += static_cast<int>(logproto::kMaxPayload)) {
            const int chunk = n - pos < static_cast<int>(logproto::kMaxPayload) ? n - pos
                                                                                  : static_cast<int>(logproto::kMaxPayload);
            ok = telemetry::send(logproto::FrameType::Text, buf + pos, static_cast<std::size_t>(chunk)) && ok;
        }
        return ok;
    }
    // bsp::uart::write queues the whole line atomically, so lines from different tasks never interleave.
    return bsp::uart::write(buf, static_cast<std::size_t>(n));
}

}  // namespace console
