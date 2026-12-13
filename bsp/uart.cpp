#include "board.hpp"

#include "stm32f4xx.h"

namespace bsp::uart {

namespace {
void put(char c) {
    while (!(USART2->SR & USART_SR_TXE)) {
    }
    USART2->DR = static_cast<uint8_t>(c);
}
}  // namespace

void init(uint32_t baud) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;

    // PA2 = USART2_TX, PA3 = USART2_RX: alternate function 7.
    GPIOA->MODER = (GPIOA->MODER & ~(GPIO_MODER_MODER2 | GPIO_MODER_MODER3)) |
                   (2U << GPIO_MODER_MODER2_Pos) | (2U << GPIO_MODER_MODER3_Pos);
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(GPIO_AFRL_AFSEL2 | GPIO_AFRL_AFSEL3)) |
                    (7U << GPIO_AFRL_AFSEL2_Pos) | (7U << GPIO_AFRL_AFSEL3_Pos);
    GPIOA->PUPDR = (GPIOA->PUPDR & ~GPIO_PUPDR_PUPD3) | (1U << GPIO_PUPDR_PUPD3_Pos);  // RX pull-up

    USART2->CR1 = 0;
    USART2->BRR = (clock::kPclk1Hz + baud / 2) / baud;  // 16x oversampling
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
}

void write(const char* data, std::size_t len) {
    for (std::size_t i = 0; i < len; ++i) {
        if (data[i] == '\n') {
            put('\r');
        }
        put(data[i]);
    }
}

}  // namespace bsp::uart

// C entry point for newlib's _write() in syscalls.c.
extern "C" void bsp_uart_write(const char* data, std::size_t len) { bsp::uart::write(data, len); }
