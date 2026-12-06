#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"
#include <cstdint>

struct BatteryTelemetry {
    bool valid = false;
    uint16_t voltage_mv = 0;
    int16_t current_ma = 0;       // Negative = discharging, positive = charging
    int16_t avg_current_ma = 0;
    int32_t power_mw = 0;         // Signed power (negative = discharging)
    uint16_t soc_percent = 0;
    uint16_t remaining_mah = 0;
    uint16_t full_charge_mah = 0;
    float temp_c = 0.0f;
    bool charging = false;
};

// TI BQ27220 Single-Cell Fuel Gauge (I2C addr 0x55 on LP_I2C_NUM_0)
class Bq27220 {
public:
    ~Bq27220();
    esp_err_t init(i2c_master_bus_handle_t bus, uint8_t addr = 0x55);
    bool is_ready() const { return dev_ != nullptr; }
    esp_err_t sample(BatteryTelemetry* out);

private:
    esp_err_t read_u16(uint8_t reg, uint16_t* val);
    i2c_master_dev_handle_t dev_ = nullptr;
};
