// Bus windows: the quiet part of each ICM-20948 sample period, when other chips may use the I2C bus.
//
// The ICM-20948 delays its data-ready pulse while the bus is busy, even with traffic for other
// chips, which would put up to 0.4 ms of error into its timestamps. So the other tasks that read
// sensors (the second IMU, the barometer) do their transfers only in windows: after the sensor task
// has done its own transfers for a sample, until that sample's next edge. Each reader claims its
// bus time from the window, so two readers never plan more traffic than the window holds.
//
// When the ICM-20948 is not sampling (absent, stopped, or being re-initialised) there are no
// windows, and readers go ahead at once.
#pragma once

#include <cstdint>

namespace bus_window {

// The sensor task, when its transfers for the sample at `edge_us` are done.
void open(uint32_t edge_us, uint32_t period_us);

// The calling task is sent `notify_bit` (eSetBits) whenever a window opens. At most 4 tasks.
void subscribe(uint32_t notify_bit);

// True when no window has opened for over two ICM-20948 periods, or none ever has.
bool stopped();

// Waits until `budget_us` of bus time fits in the current or next window and claims it, or returns
// at once if the windows have stopped. Waits on `notify_bit`, as passed to subscribe().
void wait(uint32_t budget_us, uint32_t notify_bit);

}  // namespace bus_window
