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
// Transmit is DMA-driven (DMA1 Stream 6, channel 4) from a 2 KiB ring buffer.
namespace uart {
void init(uint32_t baud);

// Queue bytes for transmission and return immediately; "\n" is sent as "\r\n".
// All-or-nothing: if the whole message does not fit in the ring buffer it is dropped,
// counted in dropped_bytes(), and false is returned. Never blocks, so it is safe from
// any task or ISR. Interrupts are masked only while the bytes are copied.
bool write(const char* data, std::size_t len);

// Polled transmit for fatal-error paths: finishes the DMA transfer in progress, drains
// everything still queued, then sends `data` byte by byte. Works with interrupts disabled.
void write_blocking(const char* data, std::size_t len);

// Wait until everything queued has been sent. Needs interrupts enabled.
void flush();

// Bytes dropped since boot because the ring buffer was full.
uint32_t dropped_bytes();
}  // namespace uart

// DWT cycle counter (100 MHz): for timing code. Wraps every ~43 s; subtract as uint32_t.
namespace cycles {
void init();
uint32_t now();
inline constexpr uint32_t to_us(uint32_t c) { return c / (clock::kSysclkHz / 1'000'000); }
}  // namespace cycles

}  // namespace bsp
