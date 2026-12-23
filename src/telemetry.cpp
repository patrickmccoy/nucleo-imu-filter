#include "telemetry.hpp"

#include <atomic>

#include "board.hpp"

namespace telemetry {

namespace {
std::atomic<bool> g_logging{false};
}

bool logging() { return g_logging.load(std::memory_order_relaxed); }

void set_logging(bool on) {
    if (on && !g_logging.load(std::memory_order_relaxed)) {
        // A lone delimiter ends whatever text came before, so the reader's first frame decodes.
        const uint8_t delimiter = 0x00;
        (void)bsp::uart::write_raw(&delimiter, 1);
    }
    g_logging.store(on, std::memory_order_relaxed);
}

bool send(logproto::FrameType type, const void* payload, std::size_t len) {
    uint8_t frame[logproto::kMaxFrame];
    const std::size_t n = logproto::encode(type, payload, len, frame);
    return n != 0 && bsp::uart::write_raw(frame, n);
}

}  // namespace telemetry
