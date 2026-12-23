#include "board.hpp"

#include "stm32f4xx.h"

namespace bsp::imu_int {

namespace {
constexpr uint32_t kPin = 8;  // PA8
constexpr uint32_t kIrqPriority = 6;
Callback g_callback = nullptr;
}  // namespace

void init(Callback on_edge) {
    g_callback = on_edge;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;

    GPIOA->MODER &= ~(3U << (kPin * 2));                                       // input
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3U << (kPin * 2))) | (2U << (kPin * 2));  // pull-down

    SYSCFG->EXTICR[2] &= ~SYSCFG_EXTICR3_EXTI8;  // EXTI8 <- port A
    EXTI->RTSR |= (1U << kPin);
    EXTI->FTSR &= ~(1U << kPin);
    EXTI->PR = (1U << kPin);

    NVIC_SetPriority(EXTI9_5_IRQn, kIrqPriority);
    NVIC_EnableIRQ(EXTI9_5_IRQn);
}

void enable(bool on) {
    if (on) {
        EXTI->PR = (1U << kPin);
        EXTI->IMR |= (1U << kPin);
    } else {
        EXTI->IMR &= ~(1U << kPin);
    }
}

}  // namespace bsp::imu_int

extern "C" void EXTI9_5_IRQHandler() {
    const uint32_t t_us = bsp::timer::micros();
    if (EXTI->PR & (1U << 8)) {
        EXTI->PR = (1U << 8);
        if (bsp::imu_int::g_callback != nullptr) {
            bsp::imu_int::g_callback(t_us);
        }
    }
}
