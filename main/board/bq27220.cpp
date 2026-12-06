#include "board/bq27220.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "bq27220";
// Standard BQ27220 command registers (little-endian 16-bit)
constexpr uint8_t kCmdTemp          = 0x06;  // 0.1 K
constexpr uint8_t kCmdVoltage       = 0x08;  // mV
constexpr uint8_t kCmdBatteryStatus = 0x0A;
constexpr uint8_t kCmdCurrent       = 0x0C;  // mA (signed)
constexpr uint8_t kCmdRemCap        = 0x10;  // mAh
constexpr uint8_t kCmdFullCap       = 0x12;  // mAh
constexpr uint8_t kCmdAvgCurrent    = 0x14;  // mA (signed)
constexpr uint8_t kCmdSoc           = 0x2C;  // %
}  // namespace

Bq27220::~Bq27220() {
    if (dev_) {
        i2c_master_bus_rm_device(dev_);
        dev_ = nullptr;
    }
}

esp_err_t Bq27220::init(i2c_master_bus_handle_t bus, uint8_t addr) {
    if (dev_) return ESP_OK;

    esp_err_t err = i2c_master_probe(bus, addr, 50);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "BQ27220 not detected at 0x%02X (%s)", addr, esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address = addr;
    cfg.scl_speed_hz = 100000;
    err = i2c_master_bus_add_device(bus, &cfg, &dev_);
    if (err != ESP_OK) return err;

    BatteryTelemetry t;
    if (sample(&t) == ESP_OK) {
        ESP_LOGI(TAG, "BQ27220 ready: %u mV, %d mA, %u%%, %.1f C",
                 t.voltage_mv, t.current_ma, t.soc_percent, t.temp_c);
    }
    return ESP_OK;
}

esp_err_t Bq27220::read_u16(uint8_t reg, uint16_t* val) {
    if (!dev_ || !val) return ESP_ERR_INVALID_ARG;
    uint8_t buf[2] = {0, 0};
    esp_err_t err = i2c_master_transmit_receive(dev_, &reg, 1, buf, sizeof(buf), 50);
    if (err != ESP_OK) return err;
    *val = static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8);
    return ESP_OK;
}

esp_err_t Bq27220::sample(BatteryTelemetry* out) {
    if (!out) return ESP_ERR_INVALID_ARG;
    if (!dev_) {
        out->valid = false;
        return ESP_ERR_INVALID_STATE;
    }

    uint16_t v_mv = 0, raw_i = 0, raw_avg_i = 0, soc = 0, rem = 0, full = 0, raw_t = 0, status = 0;
    esp_err_t err = read_u16(kCmdVoltage, &v_mv);
    if (err != ESP_OK) {
        out->valid = false;
        return err;
    }
    read_u16(kCmdCurrent, &raw_i);
    read_u16(kCmdAvgCurrent, &raw_avg_i);
    read_u16(kCmdSoc, &soc);
    read_u16(kCmdRemCap, &rem);
    read_u16(kCmdFullCap, &full);
    read_u16(kCmdTemp, &raw_t);
    read_u16(kCmdBatteryStatus, &status);

    out->valid = true;
    out->voltage_mv = v_mv;
    out->current_ma = static_cast<int16_t>(raw_i);
    out->avg_current_ma = static_cast<int16_t>(raw_avg_i);
    out->power_mw = (static_cast<int32_t>(v_mv) * static_cast<int32_t>(out->current_ma)) / 1000;
    out->soc_percent = (soc <= 100) ? soc : 100;
    out->remaining_mah = rem;
    out->full_charge_mah = full;
    out->temp_c = (static_cast<float>(raw_t) * 0.1f) - 273.15f;
    // Bit 0 (DSG) = 0 means charging or full/external power
    out->charging = ((status & 0x0001) == 0) && (out->current_ma >= 0);
    return ESP_OK;
}
