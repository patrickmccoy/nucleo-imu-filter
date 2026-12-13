// Thread-safe formatted output to the ST-LINK virtual COM port.
#pragma once

namespace console {

// Create the output mutex. Call once from main() before starting the scheduler.
void init();

// printf-style output (supports %f). Lines are truncated at 255 characters.
// Usable before the scheduler starts and from any task, but not from ISRs.
void print(const char* fmt, ...) __attribute__((format(printf, 1, 2)));

}  // namespace console
