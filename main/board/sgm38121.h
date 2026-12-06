#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"
#include <cstdint>

// SGM38121 4-channel camera LDO PMIC (I2C addr 0x28 on I2C_NUM_1).
// Used in this low-power SDR firmware strictly to ensure all camera rails
// (DVDD1, DVDD2, AVDD1, AVDD2) are forced OFF at boot so they burn 0 mA.
class Sgm38121 {
public:
    ~Sgm38121();
    esp_err_t init_and_disable_all(i2c_master_bus_handle_t bus, uint8_t addr = 0x28);
    bool is_ready() const { return dev_ != nullptr; }

private:
    i2c_master_dev_handle_t dev_ = nullptr;
};
