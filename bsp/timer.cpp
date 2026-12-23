#include "board.hpp"

#include "stm32f4xx.h"

namespace bsp::timer {

void init() {
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    // APB1 prescaler is 2, so the timer clock is 2 x PCLK1 = 100 MHz.
    constexpr uint32_t kTimerClockHz = 2 * clock::kPclk1Hz;
    TIM2->CR1 = 0;
    TIM2->PSC = kTimerClockHz / 1'000'000 - 1;
    TIM2->ARR = 0xFFFF'FFFF;
    TIM2->CNT = 0;
    TIM2->EGR = TIM_EGR_UG;  // load the prescaler now
    TIM2->CR1 = TIM_CR1_CEN;
}

uint32_t micros() { return TIM2->CNT; }

}  // namespace bsp::timer
