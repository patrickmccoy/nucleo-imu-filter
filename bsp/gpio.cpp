#include "board.hpp"

#include "stm32f4xx.h"

namespace bsp::led {

namespace {
constexpr uint32_t kPin = 5;  // PA5
}

void init() {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;
    GPIOA->MODER = (GPIOA->MODER & ~(3U << (kPin * 2))) | (1U << (kPin * 2));  // output
    GPIOA->OTYPER &= ~(1U << kPin);                                            // push-pull
    GPIOA->OSPEEDR &= ~(3U << (kPin * 2));                                     // low speed
    GPIOA->PUPDR &= ~(3U << (kPin * 2));                                       // no pull
    set(false);
}

void set(bool on) { GPIOA->BSRR = on ? (1U << kPin) : (1U << (kPin + 16)); }

void toggle() { set(!(GPIOA->ODR & (1U << kPin))); }

}  // namespace bsp::led
