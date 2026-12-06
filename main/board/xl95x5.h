#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <cstdint>

// Thread-safe driver for XL9535 / XL9555 16-bit I2C IO Expanders.
// Maintains RAM shadow copies of output & direction registers so that:
//  1) Output levels can be preloaded BEFORE switching pins to output mode
//     (preventing spurious rail/reset glitches at boot).
//  2) Register drift (e.g., from physical reset button glitches, Issue #38)
//     can be detected and healed automatically.
class Xl95x5 {
public:
    Xl95x5() = default;
    ~Xl95x5();

    esp_err_t init(i2c_master_bus_handle_t bus, uint8_t i2c_addr, uint32_t clk_hz = 100000);
    bool is_ready() const { return dev_ != nullptr; }

    // Preload a pin's output bit in shadow + hardware output register without
    // changing its direction yet.
    esp_err_t write_pin(uint8_t pin, bool level);

    // Configure pin direction (true = output, false = input).
    esp_err_t set_direction(uint8_t pin, bool is_output);

    // Convenience: preload level first, then set as output.
    esp_err_t config_output(uint8_t pin, bool initial_level);

    // Read input level of pin (0..15).
    esp_err_t read_pin(uint8_t pin, bool* level);

    // Bulk apply shadow registers (used for boot preload and glitch healing).
    esp_err_t sync_shadow_to_hw();

    // Check if hardware output/config registers diverged from shadow; if so, restore.
    esp_err_t verify_and_heal(bool* healed_out = nullptr);

private:
    esp_err_t write_reg16(uint8_t reg, uint16_t val);
    esp_err_t read_reg16(uint8_t reg, uint16_t* val);

    i2c_master_dev_handle_t dev_ = nullptr;
    SemaphoreHandle_t lock_ = nullptr;
    uint16_t out_shadow_ = 0xFFFF;   // Power-on default: all HIGH
    uint16_t cfg_shadow_ = 0xFFFF;   // Power-on default: all INPUT (1 = input, 0 = output)
};
