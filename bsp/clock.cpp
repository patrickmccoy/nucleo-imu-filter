#include "board.hpp"

#include "stm32f4xx.h"

namespace bsp::clock {

void init() {
    // Voltage scale 1 is required for SYSCLK above 84 MHz.
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;  // wait for the clock enable to take effect
    PWR->CR = (PWR->CR & ~PWR_CR_VOS) | PWR_CR_VOS;

    // 100 MHz at 2.7-3.6 V needs 3 flash wait states. Set them before raising the clock.
    FLASH->ACR = FLASH_ACR_LATENCY_3WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_3WS) {
    }

    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {
    }

    // PLL source HSI 16 MHz: /M=16 -> 1 MHz, xN=400 -> VCO 400 MHz, /P=4 -> 100 MHz, /Q=8 -> 50 MHz.
    RCC->CR &= ~RCC_CR_PLLON;
    while (RCC->CR & RCC_CR_PLLRDY) {
    }
    RCC->PLLCFGR = (16U << RCC_PLLCFGR_PLLM_Pos) |
                   (400U << RCC_PLLCFGR_PLLN_Pos) |
                   (1U << RCC_PLLCFGR_PLLP_Pos) |  // 0b01 -> divide by 4
                   (8U << RCC_PLLCFGR_PLLQ_Pos);   // PLLSRC = 0 -> HSI
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {
    }
    while (!(PWR->CSR & PWR_CSR_VOSRDY)) {
    }

    RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1 | RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
    }

    SystemCoreClockUpdate();
}

}  // namespace bsp::clock

namespace bsp::cycles {

void init() {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t now() { return DWT->CYCCNT; }

}  // namespace bsp::cycles
