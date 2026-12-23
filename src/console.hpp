// Formatted output to the ST-LINK virtual COM port.
#pragma once

namespace console {

// printf-style output (supports %f). Lines are truncated at 255 characters.
// Formats on the caller's stack, then queues the bytes for DMA transmission and returns
// without waiting. If the transmit buffer is full the whole line is dropped (see
// bsp::uart::dropped_bytes()) and false is returned. Not for ISRs: %f allocates.
// While the binary log is on, the text goes out as Text frames instead.
bool print(const char* fmt, ...) __attribute__((format(printf, 1, 2)));

}  // namespace console
