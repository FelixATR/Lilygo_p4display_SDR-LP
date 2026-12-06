#include "board/xl95x5.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "xl95x5";
constexpr uint8_t kRegInput0  = 0x00;
constexpr uint8_t kRegOutput0 = 0x02;
constexpr uint8_t kRegConfig0 = 0x06;
}  // namespace

Xl95x5::~Xl95x5() {
    if (dev_) {
        i2c_master_bus_rm_device(dev_);
        dev_ = nullptr;
    }
    if (lock_) {
        vSemaphoreDelete(lock_);
        lock_ = nullptr;
    }
}

esp_err_t Xl95x5::init(i2c_master_bus_handle_t bus, uint8_t i2c_addr, uint32_t clk_hz) {
    if (dev_) return ESP_OK;

    if (!lock_) {
        lock_ = xSemaphoreCreateMutex();
        if (!lock_) return ESP_ERR_NO_MEM;
    }

    esp_err_t err = i2c_master_probe(bus, i2c_addr, 50);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Expander 0x%02X not detected (%s)", i2c_addr, esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address = i2c_addr;
    cfg.scl_speed_hz = clk_hz;

    err = i2c_master_bus_add_device(bus, &cfg, &dev_);
    if (err != ESP_OK) return err;

    // Read current hardware registers into shadow so we start synchronized.
    uint16_t cur_out = 0xFFFF, cur_cfg = 0xFFFF;
    if (read_reg16(kRegOutput0, &cur_out) == ESP_OK) out_shadow_ = cur_out;
    if (read_reg16(kRegConfig0, &cur_cfg) == ESP_OK) cfg_shadow_ = cur_cfg;

    ESP_LOGI(TAG, "Expander 0x%02X ready (out=0x%04X cfg=0x%04X)", i2c_addr, out_shadow_, cfg_shadow_);
    return ESP_OK;
}

esp_err_t Xl95x5::write_reg16(uint8_t reg, uint16_t val) {
    if (!dev_) return ESP_ERR_INVALID_STATE;
    uint8_t buf[3] = {reg, static_cast<uint8_t>(val & 0xFF), static_cast<uint8_t>((val >> 8) & 0xFF)};
    return i2c_master_transmit(dev_, buf, sizeof(buf), 50);
}

esp_err_t Xl95x5::read_reg16(uint8_t reg, uint16_t* val) {
    if (!dev_ || !val) return ESP_ERR_INVALID_ARG;
    uint8_t buf[2] = {0, 0};
    esp_err_t err = i2c_master_transmit_receive(dev_, &reg, 1, buf, sizeof(buf), 50);
    if (err != ESP_OK) return err;
    *val = static_cast<uint16_t>(buf[0]) | (static_cast<uint16_t>(buf[1]) << 8);
    return ESP_OK;
}

esp_err_t Xl95x5::write_pin(uint8_t pin, bool level) {
    if (pin >= 16 || !dev_) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(lock_, portMAX_DELAY);
    if (level) {
        out_shadow_ |= static_cast<uint16_t>(1U << pin);
    } else {
        out_shadow_ &= static_cast<uint16_t>(~(1U << pin));
    }
    esp_err_t err = write_reg16(kRegOutput0, out_shadow_);
    xSemaphoreGive(lock_);
    return err;
}

esp_err_t Xl95x5::set_direction(uint8_t pin, bool is_output) {
    if (pin >= 16 || !dev_) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(lock_, portMAX_DELAY);
    if (is_output) {
        cfg_shadow_ &= static_cast<uint16_t>(~(1U << pin));  // 0 = output
    } else {
        cfg_shadow_ |= static_cast<uint16_t>(1U << pin);     // 1 = input
    }
    esp_err_t err = write_reg16(kRegConfig0, cfg_shadow_);
    xSemaphoreGive(lock_);
    return err;
}

esp_err_t Xl95x5::config_output(uint8_t pin, bool initial_level) {
    esp_err_t err = write_pin(pin, initial_level);
    if (err != ESP_OK) return err;
    return set_direction(pin, true);
}

esp_err_t Xl95x5::read_pin(uint8_t pin, bool* level) {
    if (pin >= 16 || !dev_ || !level) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(lock_, portMAX_DELAY);
    uint16_t in_val = 0;
    esp_err_t err = read_reg16(kRegInput0, &in_val);
    xSemaphoreGive(lock_);
    if (err == ESP_OK) {
        *level = ((in_val >> pin) & 1U) != 0;
    }
    return err;
}

esp_err_t Xl95x5::sync_shadow_to_hw() {
    if (!dev_) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(lock_, portMAX_DELAY);
    esp_err_t err = write_reg16(kRegOutput0, out_shadow_);
    if (err == ESP_OK) {
        err = write_reg16(kRegConfig0, cfg_shadow_);
    }
    xSemaphoreGive(lock_);
    return err;
}

esp_err_t Xl95x5::verify_and_heal(bool* healed_out) {
    if (healed_out) *healed_out = false;
    if (!dev_) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(lock_, portMAX_DELAY);
    uint16_t hw_out = 0, hw_cfg = 0;
    esp_err_t err = read_reg16(kRegOutput0, &hw_out);
    if (err == ESP_OK) err = read_reg16(kRegConfig0, &hw_cfg);
    if (err == ESP_OK && (hw_out != out_shadow_ || hw_cfg != cfg_shadow_)) {
        ESP_LOGW(TAG, "Expander drift detected (out 0x%04X!=0x%04X cfg 0x%04X!=0x%04X), healing!",
                 hw_out, out_shadow_, hw_cfg, cfg_shadow_);
        err = write_reg16(kRegOutput0, out_shadow_);
        if (err == ESP_OK) err = write_reg16(kRegConfig0, cfg_shadow_);
        if (healed_out) *healed_out = (err == ESP_OK);
    }
    xSemaphoreGive(lock_);
    return err;
}
