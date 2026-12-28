#include "fake_i2c.hpp"

namespace fake {

Bus& Bus::instance() {
    static Bus bus;
    return bus;
}

void Bus::reset() { *this = Bus{}; }

void Bus::fail_transfer(int n, bsp::i2c::Status status) { failures_[count_ + n] = status; }

int Bus::last_write(uint8_t addr, uint8_t reg) const {
    for (auto it = log_.rbegin(); it != log_.rend(); ++it) {
        if (it->write && it->addr == addr && it->reg == reg && !it->data.empty()) {
            return it->data[0];
        }
    }
    return -1;
}

Device* Bus::find(uint8_t addr) const {
    const auto it = devices_.find(addr);
    return it != devices_.end() && it->second->present() ? it->second : nullptr;
}

bool Bus::probe(uint8_t addr) const { return find(addr) != nullptr; }

bool Bus::take_failure(bsp::i2c::Status& s) {
    const auto it = failures_.find(count_++);
    if (it == failures_.end()) {
        return false;
    }
    s = it->second;
    failures_.erase(it);
    return true;
}

bsp::i2c::Status Bus::read_regs(uint8_t addr, uint8_t reg, uint8_t* data, std::size_t len) {
    if (bsp::i2c::Status s; take_failure(s)) {
        return s;
    }
    Device* d = find(addr);
    if (!d) {
        return bsp::i2c::Status::Nack;
    }
    d->read(reg, data, len);
    log_.push_back({addr, reg, false, std::vector<uint8_t>(data, data + len)});
    return bsp::i2c::Status::Ok;
}

bsp::i2c::Status Bus::write_regs(uint8_t addr, uint8_t reg, const uint8_t* data, std::size_t len) {
    if (bsp::i2c::Status s; take_failure(s)) {
        return s;
    }
    Device* d = find(addr);
    if (!d) {
        return bsp::i2c::Status::Nack;
    }
    log_.push_back({addr, reg, true, std::vector<uint8_t>(data, data + len)});
    d->write(reg, data, len);
    return bsp::i2c::Status::Ok;
}

}  // namespace fake

namespace bsp::i2c {

const char* to_string(Status s) {
    switch (s) {
        case Status::Ok: return "ok";
        case Status::Nack: return "nack";
        case Status::Timeout: return "timeout";
        case Status::BusError: return "bus error";
        case Status::ArbitrationLost: return "arbitration lost";
        case Status::BusStuck: return "bus stuck";
    }
    return "?";
}
Status init(Speed) { return Status::Ok; }
Status recover() { return fake::Bus::instance().recover(); }
bool probe(uint8_t addr) { return fake::Bus::instance().probe(addr); }
Status read_regs(uint8_t addr, uint8_t reg, uint8_t* data, std::size_t len) {
    return fake::Bus::instance().read_regs(addr, reg, data, len);
}
Status write_regs(uint8_t addr, uint8_t reg, const uint8_t* data, std::size_t len) {
    return fake::Bus::instance().write_regs(addr, reg, data, len);
}

}  // namespace bsp::i2c
