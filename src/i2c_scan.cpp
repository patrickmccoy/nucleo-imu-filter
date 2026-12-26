#include "i2c_scan.hpp"

#include "board.hpp"
#include "console.hpp"

namespace {

struct KnownChip {
    uint8_t addr;
    uint8_t who_am_i_reg;
    uint8_t who_am_i;
    const char* name;
};

// Addresses depend on an address pin on each chip; both options are listed.
constexpr KnownChip kKnown[] = {
    {0x68, 0x00, 0xEA, "ICM-20948 (AD0 low)"},
    {0x69, 0x00, 0xEA, "ICM-20948 (AD0 high)"},
    {0x0C, 0x01, 0x09, "AK09916 magnetometer (ICM-20948 in bypass mode)"},
    {0x6A, 0x0F, 0x6C, "LSM6DSOX (SA0 low)"},
    {0x6B, 0x0F, 0x6C, "LSM6DSOX (SA0 high)"},
    {0x1C, 0x0F, 0x3D, "LIS3MDL (SA1 low)"},
    {0x1E, 0x0F, 0x3D, "LIS3MDL (SA1 high)"},
    {0x76, 0x00, 0x50, "BMP388 (SDO low)"},
    {0x77, 0x00, 0x50, "BMP388 (SDO high)"},
};

void identify(uint8_t addr) {
    for (const KnownChip& chip : kKnown) {
        if (chip.addr != addr) {
            continue;
        }
        uint8_t id = 0;
        const bsp::i2c::Status s = bsp::i2c::read_regs(addr, chip.who_am_i_reg, &id, 1);
        if (s != bsp::i2c::Status::Ok) {
            console::print("  0x%02X: responds, but reading reg 0x%02X failed (%s)\n", addr,
                           chip.who_am_i_reg, bsp::i2c::to_string(s));
        } else if (id == chip.who_am_i) {
            console::print("  0x%02X: %s, WHO_AM_I 0x%02X ok\n", addr, chip.name, id);
        } else {
            console::print("  0x%02X: reg 0x%02X = 0x%02X, expected 0x%02X for %s\n", addr,
                           chip.who_am_i_reg, id, chip.who_am_i, chip.name);
        }
        return;
    }
    console::print("  0x%02X: unknown device\n", addr);
}

}  // namespace

void i2c_scan() {
    const bsp::i2c::Status init = bsp::i2c::init(bsp::i2c::Speed::Standard100k);
    console::print("I2C1 scan (SCL PB8/D15, SDA PB9/D14, 100 kHz)\n");
    if (init != bsp::i2c::Status::Ok) {
        console::print("  bus init: %s -- check wiring and that nothing shorts SDA to GND\n",
                       bsp::i2c::to_string(init));
        return;
    }
    int found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        if (bsp::i2c::probe(addr)) {
            ++found;
            identify(addr);
        }
    }
    if (found == 0) {
        console::print("  no devices: check 3V3/GND, SDA/SCL not swapped, pull-ups present, "
                       "and (ICM-20948) NCS tied high for I2C mode\n");
    }
}
