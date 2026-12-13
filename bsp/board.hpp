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
namespace uart {
void init(uint32_t baud);
// Blocking, polled transmit. "\n" is sent as "\r\n". Safe to call with interrupts disabled.
void write(const char* data, std::size_t len);
}  // namespace uart

}  // namespace bsp
