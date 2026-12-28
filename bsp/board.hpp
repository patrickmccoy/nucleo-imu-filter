// Board support for the Nucleo-F411RE (register level, CMSIS only).
#pragma once

#include <cstddef>
#include <cstdint>

namespace bsp {

namespace clock {
// SYSCLK = 100 MHz from HSI (16 MHz) via the PLL. USB is not used, so PLLQ is not tuned for 48 MHz.
inline constexpr uint32_t kSysclkHz = 100'000'000;
inline constexpr uint32_t kPclk1Hz  = kSysclkHz / 2;  // APB1 max 50 MHz
inline constexpr uint32_t kPclk2Hz  = kSysclkHz;      // APB2 max 100 MHz
void init();
}  // namespace clock

// User LED LD2 on PA5.
namespace led {
void init();
void set(bool on);
void toggle();
}  // namespace led

// USART2 on PA2 (TX) / PA3 (RX), routed to the ST-LINK virtual COM port.
// Transmit is DMA-driven (DMA1 Stream 6, channel 4) from a 4 KiB ring buffer.
// Receive is interrupt-driven: each byte is handed to the callback set with set_rx_callback().
namespace uart {
void init(uint32_t baud);

// Queue bytes for transmission and return immediately; "\n" is sent as "\r\n".
// All-or-nothing: if the whole message does not fit in the ring buffer it is dropped,
// counted in dropped_bytes(), and false is returned. Never blocks, so it is safe from
// any task or ISR. Interrupts are masked only while the bytes are copied.
bool write(const char* data, std::size_t len);

// Same as write(), but sends the bytes unchanged (for binary frames).
bool write_raw(const uint8_t* data, std::size_t len);

// Called from the USART2 interrupt (NVIC priority 6, FreeRTOS FromISR APIs allowed) for every
// received byte. Pass nullptr to ignore received bytes.
using RxCallback = void (*)(uint8_t byte);
void set_rx_callback(RxCallback cb);

// Receive counters since boot: bytes received, bytes with framing or noise errors (wrong baud
// rate), and bytes lost because the previous one had not been read yet (overrun).
uint32_t rx_bytes();
uint32_t rx_errors();
uint32_t rx_overruns();

// Polled transmit for fatal-error paths: finishes the DMA transfer in progress, drains
// everything still queued, then sends `data` byte by byte. Works with interrupts disabled.
void write_blocking(const char* data, std::size_t len);

// Wait until everything queued has been sent. Needs interrupts enabled.
void flush();

// Bytes dropped since boot because the ring buffer was full.
uint32_t dropped_bytes();
}  // namespace uart

// I2C1 master on PB8 (SCL, Arduino D15) / PB9 (SDA, Arduino D14). Polled and blocking,
// with a timeout on every step. Not thread-safe: one caller at a time.
namespace i2c {
enum class Status : uint8_t { Ok, Nack, Timeout, BusError, ArbitrationLost, BusStuck };
const char* to_string(Status s);

enum class Speed : uint32_t { Standard100k = 100'000, Fast400k = 400'000 };

// Frees a bus left mid-transfer by a reset (up to 9 SCL pulses), then enables the peripheral.
// Returns BusStuck if SDA is still held low afterwards.
Status init(Speed speed);

// Full recovery after a failed transfer or a slave holding SDA low: resets the peripheral,
// clocks the bus free (up to 9 SCL pulses + STOP) and reconfigures at the current speed.
// Called automatically on timeouts, bus errors and lost arbitration.
Status recover();

// True if a device acknowledges `addr` (7-bit).
bool probe(uint8_t addr);

// Register access: write `reg`, then read or write `len` bytes (register auto-increment is device-specific).
Status read_regs(uint8_t addr, uint8_t reg, uint8_t* data, std::size_t len);
Status write_regs(uint8_t addr, uint8_t reg, const uint8_t* data, std::size_t len);
}  // namespace i2c

// Microsecond timestamps from TIM2 (32-bit, free-running at 1 MHz). Wraps every 71.6 min;
// compute intervals with uint32_t subtraction.
namespace timer {
void init();
uint32_t micros();
}  // namespace timer

// Data-ready interrupt from the IMU on PA8 (Arduino D7), rising edge, EXTI line 8.
// The handler latches timer::micros() as close to the edge as possible and passes it to
// `on_edge`, which runs in interrupt context at NVIC priority 6 (FreeRTOS FromISR APIs allowed).
namespace imu_int {
using Callback = void (*)(uint32_t t_us);
void init(Callback on_edge);
void enable(bool on);
}  // namespace imu_int

// Data-ready interrupt of the second IMU (LSM6DSOX INT1) on PB10 (D6), rising edge, EXTI10.
// Same priority and contract as imu_int.
namespace imu2_int {
void init(imu_int::Callback on_edge);
void enable(bool on);
}  // namespace imu2_int

// DWT cycle counter (100 MHz): for timing code. Wraps every ~43 s; subtract as uint32_t.
namespace cycles {
void init();
uint32_t now();
inline constexpr uint32_t to_us(uint32_t c) { return c / (clock::kSysclkHz / 1'000'000); }
}  // namespace cycles

}  // namespace bsp
