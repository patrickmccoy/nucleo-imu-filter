// A simulated I2C bus for host tests: devices are registered at addresses and implement register
// reads and writes; the bus can be told to fail chosen transfers. Implements bsp::i2c.
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <vector>

#include "board.hpp"

namespace fake {

class Device {
public:
    virtual ~Device() = default;
    // Register access starting at `reg`, auto-incrementing.
    virtual void read(uint8_t reg, uint8_t* data, std::size_t len) = 0;
    virtual void write(uint8_t reg, const uint8_t* data, std::size_t len) = 0;
    // False hides the device from the bus (no ACK), e.g. the AK09916 outside bypass mode.
    virtual bool present() const { return true; }
};

struct Transfer {
    uint8_t addr;
    uint8_t reg;
    bool write;
    std::vector<uint8_t> data;  // written bytes, or the bytes returned
};

class Bus {
public:
    static Bus& instance();
    void reset();  // forget devices, failures and the log
    void attach(uint8_t addr, Device* dev) { devices_[addr] = dev; }
    void detach(uint8_t addr) { devices_.erase(addr); }

    // The n-th register transfer from now (0 = the next one) fails with `status`.
    void fail_transfer(int n, bsp::i2c::Status status = bsp::i2c::Status::Timeout);
    int transfers() const { return count_; }
    int recoveries() const { return recoveries_; }
    const std::vector<Transfer>& log() const { return log_; }
    // The last value written to (addr, reg), or -1 if never written.
    int last_write(uint8_t addr, uint8_t reg) const;

    // bsp::i2c entry points
    bool probe(uint8_t addr) const;
    bsp::i2c::Status read_regs(uint8_t addr, uint8_t reg, uint8_t* data, std::size_t len);
    bsp::i2c::Status write_regs(uint8_t addr, uint8_t reg, const uint8_t* data, std::size_t len);
    bsp::i2c::Status recover() { ++recoveries_; return bsp::i2c::Status::Ok; }

private:
    Device* find(uint8_t addr) const;
    bool take_failure(bsp::i2c::Status& s);

    std::map<uint8_t, Device*> devices_;
    std::map<int, bsp::i2c::Status> failures_;  // absolute transfer index -> status
    std::vector<Transfer> log_;
    int count_ = 0;
    int recoveries_ = 0;
};

}  // namespace fake
