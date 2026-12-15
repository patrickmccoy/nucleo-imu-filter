#include "console.hpp"

#include <cstdarg>
#include <cstdio>

#include "board.hpp"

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
    // bsp::uart::write queues the whole line atomically, so lines from different tasks never interleave.
    return bsp::uart::write(buf, static_cast<std::size_t>(n));
}

}  // namespace console
