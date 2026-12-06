#pragma once

#include "board/xl95x5.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include <cstdint>

struct TouchPoint {
    bool pressed = false;
    int16_t x = 0;
    int16_t y = 0;
};

// Goodix GT9895 capacitive touch controller (I2C addr 0x5D on LP_I2C_NUM_0)
class Gt9895Touch {
public:
    ~Gt9895Touch();
    esp_err_t init(i2c_master_bus_handle_t bus, Xl95x5* host_expander, uint8_t addr = 0x5D);
    bool is_ready() const { return dev_ != nullptr; }
    bool read(TouchPoint* out);

private:
    esp_err_t read_reg(uint32_t reg, uint8_t* dst, size_t len);
    esp_err_t write_reg(uint32_t reg, const uint8_t* src, size_t len);
    i2c_master_dev_handle_t dev_ = nullptr;
};
