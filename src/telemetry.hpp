// Output mode of the serial port: human-readable text, or binary log frames (see log_protocol.hpp).
#pragma once

#include <cstddef>

#include "log_protocol.hpp"

namespace telemetry {

// True while the binary log stream is on. console::print() then sends its text as Text frames,
// so the stream stays decodable.
bool logging();
void set_logging(bool on);

// Encodes one frame and queues it for transmission. Never blocks; returns false if the frame
// was dropped because the transmit buffer was full (counted in bsp::uart::dropped_bytes()).
bool send(logproto::FrameType type, const void* payload, std::size_t len);

}  // namespace telemetry
