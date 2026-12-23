// USART2 driver: DMA-driven transmit from a ring buffer, polled fallback for fatal errors,
// interrupt-driven receive.
//
// Producers (write) append at `head`; the DMA reads from `tail`. Each DMA transfer covers
// the contiguous run [tail, head) or [tail, end of buffer); the transfer-complete interrupt
// advances `tail` and starts the next run. All index updates happen with interrupts masked,
// so write() can be called from any context.

#include "board.hpp"

#include "stm32f4xx.h"

namespace bsp::uart {

namespace {

constexpr std::size_t kBufSize = 4096;  // power of two; ~44 ms at 921600 baud
constexpr std::size_t kMask = kBufSize - 1;
static_assert((kBufSize & kMask) == 0, "ring buffer size must be a power of two");

constexpr uint32_t kDmaChannel = 4;      // USART2_TX = DMA1 Stream 6, channel 4 (RM0383 table 27)
constexpr uint32_t kDmaIrqPriority = 6;  // >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY
constexpr uint32_t kRxIrqPriority = 6;
constexpr uint32_t kStream6Flags =
    DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;

uint8_t g_buf[kBufSize];
std::size_t g_head = 0;     // next byte to write
std::size_t g_tail = 0;     // next byte the DMA will send
std::size_t g_dma_len = 0;  // bytes in the transfer in flight, 0 when idle
uint32_t g_dropped = 0;
volatile RxCallback g_rx_callback = nullptr;
volatile uint32_t g_rx_overruns = 0;
volatile uint32_t g_rx_bytes = 0;
volatile uint32_t g_rx_errors = 0;  // framing or noise errors

class IrqLock {
public:
    IrqLock() : primask_(__get_PRIMASK()) { __disable_irq(); }
    ~IrqLock() { __set_PRIMASK(primask_); }
    IrqLock(const IrqLock&) = delete;
    IrqLock& operator=(const IrqLock&) = delete;

private:
    uint32_t primask_;
};

// Call with interrupts masked.
void start_dma() {
    if (g_dma_len != 0 || g_head == g_tail) {
        return;
    }
    const std::size_t len = (g_head > g_tail) ? g_head - g_tail : kBufSize - g_tail;
    DMA1->HIFCR = kStream6Flags;
    DMA1_Stream6->M0AR = reinterpret_cast<uint32_t>(&g_buf[g_tail]);
    DMA1_Stream6->NDTR = len;
    g_dma_len = len;
    DMA1_Stream6->CR |= DMA_SxCR_EN;
}

void put_polled(char c) {
    while (!(USART2->SR & USART_SR_TXE)) {
    }
    USART2->DR = static_cast<uint8_t>(c);
}

}  // namespace

void init(uint32_t baud) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA1EN;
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
    USART2->CR3 = USART_CR3_DMAT;
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    NVIC_SetPriority(USART2_IRQn, kRxIrqPriority);
    NVIC_EnableIRQ(USART2_IRQn);

    // DMA1 Stream 6: memory -> USART2->DR, byte transfers, memory increment, direct mode.
    DMA1_Stream6->CR = 0;
    while (DMA1_Stream6->CR & DMA_SxCR_EN) {
    }
    DMA1->HIFCR = kStream6Flags;
    DMA1_Stream6->PAR = reinterpret_cast<uint32_t>(&USART2->DR);
    DMA1_Stream6->CR = (kDmaChannel << DMA_SxCR_CHSEL_Pos) | DMA_SxCR_PL_0 | DMA_SxCR_MINC |
                       DMA_SxCR_DIR_0 | DMA_SxCR_TCIE | DMA_SxCR_TEIE;

    NVIC_SetPriority(DMA1_Stream6_IRQn, kDmaIrqPriority);
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}

namespace {

bool enqueue(const uint8_t* data, std::size_t len, bool crlf) {
    std::size_t needed = len;
    if (crlf) {
        for (std::size_t i = 0; i < len; ++i) {
            needed += (data[i] == '\n');
        }
    }

    IrqLock lock;
    const std::size_t free = kBufSize - 1 - ((g_head - g_tail) & kMask);
    if (needed > free) {
        g_dropped += needed;
        return false;
    }
    std::size_t h = g_head;
    for (std::size_t i = 0; i < len; ++i) {
        if (crlf && data[i] == '\n') {
            g_buf[h] = '\r';
            h = (h + 1) & kMask;
        }
        g_buf[h] = data[i];
        h = (h + 1) & kMask;
    }
    g_head = h;
    start_dma();
    return true;
}

}  // namespace

bool write(const char* data, std::size_t len) {
    return enqueue(reinterpret_cast<const uint8_t*>(data), len, true);
}

bool write_raw(const uint8_t* data, std::size_t len) { return enqueue(data, len, false); }

void set_rx_callback(RxCallback cb) { g_rx_callback = cb; }

uint32_t rx_bytes() { return g_rx_bytes; }

uint32_t rx_errors() { return g_rx_errors; }

uint32_t rx_overruns() { return g_rx_overruns; }

void write_blocking(const char* data, std::size_t len) {
    IrqLock lock;
    // Let the transfer in flight finish (the DMA runs without the CPU), then retire it.
    if (g_dma_len != 0) {
        while (DMA1_Stream6->CR & DMA_SxCR_EN) {
        }
        DMA1->HIFCR = kStream6Flags;
        g_tail = (g_tail + g_dma_len) & kMask;
        g_dma_len = 0;
    }
    // Send what was still queued, so the log leading up to the failure is not lost.
    while (g_tail != g_head) {
        put_polled(static_cast<char>(g_buf[g_tail]));
        g_tail = (g_tail + 1) & kMask;
    }
    for (std::size_t i = 0; i < len; ++i) {
        if (data[i] == '\n') {
            put_polled('\r');
        }
        put_polled(data[i]);
    }
    while (!(USART2->SR & USART_SR_TC)) {
    }
}

void flush() {
    for (;;) {
        {
            IrqLock lock;
            if (g_head == g_tail && g_dma_len == 0) {
                break;
            }
        }
        __NOP();
    }
    while (!(USART2->SR & USART_SR_TC)) {
    }
}

uint32_t dropped_bytes() {
    IrqLock lock;
    return g_dropped;
}

}  // namespace bsp::uart

extern "C" void DMA1_Stream6_IRQHandler() {
    using namespace bsp::uart;
    const uint32_t status = DMA1->HISR;
    DMA1->HIFCR = kStream6Flags;
    if (status & (DMA_HISR_TCIF6 | DMA_HISR_TEIF6)) {
        // On a transfer error the chunk is discarded rather than retried.
        IrqLock lock;
        g_tail = (g_tail + g_dma_len) & kMask;
        g_dma_len = 0;
        start_dma();
    }
}

extern "C" void USART2_IRQHandler() {
    using namespace bsp::uart;
    const uint32_t sr = USART2->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) {
        const auto byte = static_cast<uint8_t>(USART2->DR);  // reading SR then DR clears the flags
        if (sr & USART_SR_ORE) {
            g_rx_overruns = g_rx_overruns + 1;
        }
        if (sr & (USART_SR_FE | USART_SR_NE)) {
            g_rx_errors = g_rx_errors + 1;
        }
        g_rx_bytes = g_rx_bytes + 1;
        if ((sr & USART_SR_RXNE) && !(sr & USART_SR_FE)) {
            const RxCallback cb = g_rx_callback;
            if (cb != nullptr) {
                cb(byte);
            }
        }
    }
}

// C entry point for newlib's _write() in syscalls.c.
extern "C" void bsp_uart_write(const char* data, std::size_t len) { (void)bsp::uart::write(data, len); }
