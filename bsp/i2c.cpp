// I2C1 master driver (STM32F4 legacy I2C peripheral), polled.
// The receive sequences follow RM0383 section 18.3.3 and AN2824 for the 1-, 2- and N-byte cases.
// Several tasks share the bus: once the scheduler runs, each public call holds a mutex for the
// whole transfer (priority inheritance keeps the sensor task's wait to one transfer).

#include "board.hpp"

#include "FreeRTOS.h"
#include "semphr.h"
#include "stm32f4xx.h"

namespace bsp::i2c {


namespace {

constexpr uint32_t kSclPin = 8;  // PB8
constexpr uint32_t kSdaPin = 9;  // PB9
constexpr uint32_t kTimeoutUs = 10'000;

class IrqLock {
public:
    IrqLock() : primask_(__get_PRIMASK()) { __disable_irq(); }
    ~IrqLock() { __set_PRIMASK(primask_); }
    IrqLock(const IrqLock&) = delete;
    IrqLock& operator=(const IrqLock&) = delete;

private:
    uint32_t primask_;
};

void delay_us(uint32_t us) {
    const uint32_t start = cycles::now();
    while (cycles::to_us(cycles::now() - start) < us) {
    }
}

void set_pins_mode(uint32_t mode) {  // 1 = GPIO output, 2 = alternate function
    GPIOB->MODER = (GPIOB->MODER & ~((3U << (kSclPin * 2)) | (3U << (kSdaPin * 2)))) |
                   (mode << (kSclPin * 2)) | (mode << (kSdaPin * 2));
}

bool sda_high() { return GPIOB->IDR & (1U << kSdaPin); }

void scl(bool high) { GPIOB->BSRR = high ? (1U << kSclPin) : (1U << (kSclPin + 16)); }
void sda(bool high) { GPIOB->BSRR = high ? (1U << kSdaPin) : (1U << (kSdaPin + 16)); }

// A slave interrupted mid-read by an MCU reset can hold SDA low. Clock it out, then send a STOP.
bool recover_bus() {
    set_pins_mode(1);
    sda(true);
    scl(true);
    delay_us(10);
    for (int i = 0; i < 9 && !sda_high(); ++i) {
        scl(false);
        delay_us(5);
        scl(true);
        delay_us(5);
    }
    sda(false);
    delay_us(5);
    scl(true);
    delay_us(5);
    sda(true);  // STOP: SDA rises while SCL is high
    delay_us(5);
    return sda_high();
}

// Waits for an SR1 flag. Reports a NACK, bus error or lost arbitration as soon as it happens.
Status wait_sr1(uint32_t flag) {
    const uint32_t start = cycles::now();
    for (;;) {
        const uint32_t sr1 = I2C1->SR1;
        if (sr1 & flag) {
            return Status::Ok;
        }
        if (sr1 & I2C_SR1_AF) {
            I2C1->SR1 = ~I2C_SR1_AF;
            return Status::Nack;
        }
        if (sr1 & I2C_SR1_BERR) {
            I2C1->SR1 = ~I2C_SR1_BERR;
            return Status::BusError;
        }
        if (sr1 & I2C_SR1_ARLO) {
            I2C1->SR1 = ~I2C_SR1_ARLO;
            return Status::ArbitrationLost;
        }
        if (cycles::to_us(cycles::now() - start) > kTimeoutUs) {
            return Status::Timeout;
        }
    }
}

Status wait_not_busy() {
    const uint32_t start = cycles::now();
    while (I2C1->SR2 & I2C_SR2_BUSY) {
        if (cycles::to_us(cycles::now() - start) > kTimeoutUs) {
            return Status::Timeout;
        }
    }
    return Status::Ok;
}

void clear_addr() {
    (void)I2C1->SR1;
    (void)I2C1->SR2;
}

Speed g_speed = Speed::Standard100k;

void configure_peripheral() {
    constexpr uint32_t kPclkMhz = clock::kPclk1Hz / 1'000'000;  // 50
    I2C1->CR1 = 0;
    I2C1->CR2 = kPclkMhz << I2C_CR2_FREQ_Pos;
    if (g_speed == Speed::Fast400k) {
        // Duty 2:1: t_high = CCR, t_low = 2 CCR (in PCLK periods). 50 MHz / (3 * 42) = 397 kHz.
        I2C1->CCR = I2C_CCR_FS | ((clock::kPclk1Hz / (3 * 400'000) + 1) << I2C_CCR_CCR_Pos);
        I2C1->TRISE = kPclkMhz * 300 / 1000 + 1;  // 300 ns max rise time
    } else {
        I2C1->CCR = (clock::kPclk1Hz / (2 * 100'000)) << I2C_CCR_CCR_Pos;  // 250 -> 100 kHz
        I2C1->TRISE = kPclkMhz + 1;                                         // 1000 ns max rise time
    }
    I2C1->CR1 = I2C_CR1_PE;
}

// Resets the peripheral, frees the bus, reconfigures. Returns false if SDA is still held low.
bool reset_bus() {
    RCC->APB1RSTR |= RCC_APB1RSTR_I2C1RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_I2C1RST;
    const bool bus_free = recover_bus();
    set_pins_mode(2);
    configure_peripheral();
    return bus_free;
}

// Ends a failed transfer: send STOP, and fully recover the bus if it is wedged.
Status fail(Status s) {
    I2C1->CR1 |= I2C_CR1_STOP;
    I2C1->CR1 &= ~(I2C_CR1_ACK | I2C_CR1_POS);
    if (s == Status::Timeout || s == Status::BusError || s == Status::ArbitrationLost) {
        reset_bus();
    }
    return s;
}

Status start_and_address(uint8_t addr, bool read) {
    I2C1->CR1 |= I2C_CR1_START;
    if (Status s = wait_sr1(I2C_SR1_SB); s != Status::Ok) {
        return s;
    }
    I2C1->DR = static_cast<uint8_t>((addr << 1) | (read ? 1U : 0U));
    return wait_sr1(I2C_SR1_ADDR);
}

}  // namespace

const char* to_string(Status s) {
    switch (s) {
        case Status::Ok: return "ok";
        case Status::Nack: return "no acknowledge";
        case Status::Timeout: return "timeout";
        case Status::BusError: return "bus error";
        case Status::ArbitrationLost: return "arbitration lost";
        case Status::BusStuck: return "SDA held low";
    }
    return "?";
}

Status init_unlocked(Speed speed) {
    g_speed = speed;
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;
    // Open-drain with the internal pull-ups (~40 kOhm): only enough for short wires at 100 kHz,
    // so the breakout's own pull-ups are still expected.
    const uint32_t pins = (1U << kSclPin) | (1U << kSdaPin);
    GPIOB->OTYPER |= pins;
    GPIOB->OSPEEDR |= (2U << (kSclPin * 2)) | (2U << (kSdaPin * 2));
    GPIOB->PUPDR = (GPIOB->PUPDR & ~((3U << (kSclPin * 2)) | (3U << (kSdaPin * 2)))) |
                   (1U << (kSclPin * 2)) | (1U << (kSdaPin * 2));
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(GPIO_AFRH_AFSEL8 | GPIO_AFRH_AFSEL9)) |
                    (4U << GPIO_AFRH_AFSEL8_Pos) | (4U << GPIO_AFRH_AFSEL9_Pos);  // AF4 = I2C1

    return reset_bus() ? Status::Ok : Status::BusStuck;
}

Status recover_unlocked() { return reset_bus() ? Status::Ok : Status::BusStuck; }

bool probe_unlocked(uint8_t addr) {
    if (wait_not_busy() != Status::Ok && !reset_bus()) {
        return false;
    }
    const Status s = start_and_address(addr, false);
    if (s == Status::Ok) {
        clear_addr();
        I2C1->CR1 |= I2C_CR1_STOP;
        return true;
    }
    fail(s);
    return false;
}

Status write_regs_unlocked(uint8_t addr, uint8_t reg, const uint8_t* data, std::size_t len) {
    if (wait_not_busy() != Status::Ok && !reset_bus()) {
        return Status::BusStuck;
    }
    if (Status s = start_and_address(addr, false); s != Status::Ok) {
        return fail(s);
    }
    clear_addr();
    I2C1->DR = reg;
    for (std::size_t i = 0; i < len; ++i) {
        if (Status s = wait_sr1(I2C_SR1_TXE); s != Status::Ok) {
            return fail(s);
        }
        I2C1->DR = data[i];
    }
    if (Status s = wait_sr1(I2C_SR1_BTF); s != Status::Ok) {
        return fail(s);
    }
    I2C1->CR1 |= I2C_CR1_STOP;
    return Status::Ok;
}

Status read_regs_unlocked(uint8_t addr, uint8_t reg, uint8_t* data, std::size_t len) {
    if (len == 0) {
        return Status::Ok;
    }
    if (wait_not_busy() != Status::Ok && !reset_bus()) {
        return Status::BusStuck;
    }
    // Write the register address.
    if (Status s = start_and_address(addr, false); s != Status::Ok) {
        return fail(s);
    }
    clear_addr();
    I2C1->DR = reg;
    if (Status s = wait_sr1(I2C_SR1_BTF); s != Status::Ok) {
        return fail(s);
    }

    // Repeated start, then read.
    if (Status s = start_and_address(addr, true); s != Status::Ok) {
        return fail(s);
    }

    Status s = Status::Ok;
    if (len == 1) {
        I2C1->CR1 &= ~I2C_CR1_ACK;
        {
            IrqLock lock;  // ADDR clear and STOP must not be separated (errata)
            clear_addr();
            I2C1->CR1 |= I2C_CR1_STOP;
        }
        if ((s = wait_sr1(I2C_SR1_RXNE)) != Status::Ok) {
            return fail(s);
        }
        data[0] = static_cast<uint8_t>(I2C1->DR);
    } else if (len == 2) {
        I2C1->CR1 |= I2C_CR1_POS;
        {
            IrqLock lock;
            clear_addr();
            I2C1->CR1 &= ~I2C_CR1_ACK;
        }
        if ((s = wait_sr1(I2C_SR1_BTF)) != Status::Ok) {
            return fail(s);
        }
        {
            IrqLock lock;
            I2C1->CR1 |= I2C_CR1_STOP;
            data[0] = static_cast<uint8_t>(I2C1->DR);
        }
        data[1] = static_cast<uint8_t>(I2C1->DR);
        I2C1->CR1 &= ~I2C_CR1_POS;
    } else {
        I2C1->CR1 |= I2C_CR1_ACK;
        clear_addr();
        std::size_t remaining = len;
        uint8_t* p = data;
        while (remaining > 3) {
            if ((s = wait_sr1(I2C_SR1_RXNE)) != Status::Ok) {
                return fail(s);
            }
            *p++ = static_cast<uint8_t>(I2C1->DR);
            --remaining;
        }
        // Last three bytes: byte N-2 in DR, N-1 in the shift register.
        if ((s = wait_sr1(I2C_SR1_BTF)) != Status::Ok) {
            return fail(s);
        }
        I2C1->CR1 &= ~I2C_CR1_ACK;
        *p++ = static_cast<uint8_t>(I2C1->DR);
        if ((s = wait_sr1(I2C_SR1_BTF)) != Status::Ok) {
            return fail(s);
        }
        {
            IrqLock lock;
            I2C1->CR1 |= I2C_CR1_STOP;
            *p++ = static_cast<uint8_t>(I2C1->DR);
        }
        if ((s = wait_sr1(I2C_SR1_RXNE)) != Status::Ok) {
            return fail(s);
        }
        *p = static_cast<uint8_t>(I2C1->DR);
    }
    return Status::Ok;
}

namespace {

SemaphoreHandle_t g_mutex = nullptr;

// Held for one transfer; a no-op before the scheduler starts (the boot-time scan).
class BusLock {
public:
    BusLock() : held_(xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && g_mutex != nullptr) {
        if (held_) {
            xSemaphoreTake(g_mutex, portMAX_DELAY);
        }
    }
    ~BusLock() {
        if (held_) {
            xSemaphoreGive(g_mutex);
        }
    }
    BusLock(const BusLock&) = delete;
    BusLock& operator=(const BusLock&) = delete;

private:
    bool held_;
};

}  // namespace

Status init(Speed speed) {
    if (g_mutex == nullptr) {
        g_mutex = xSemaphoreCreateMutex();
        configASSERT(g_mutex != nullptr);
    }
    BusLock lock;
    return init_unlocked(speed);
}

Status recover() {
    BusLock lock;
    return recover_unlocked();
}

bool probe(uint8_t addr) {
    BusLock lock;
    return probe_unlocked(addr);
}

Status write_regs(uint8_t addr, uint8_t reg, const uint8_t* data, std::size_t len) {
    BusLock lock;
    return write_regs_unlocked(addr, reg, data, len);
}

Status read_regs(uint8_t addr, uint8_t reg, uint8_t* data, std::size_t len) {
    BusLock lock;
    return read_regs_unlocked(addr, reg, data, len);
}

}  // namespace bsp::i2c
