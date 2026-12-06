#include "board/gt9895_touch.h"
#include "board/p4_pins.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>

namespace {
constexpr const char* TAG = "gt9895";
// Goodix Berlin / GT9895 standard 32-bit register map
constexpr uint32_t kRegTouchEvent = 0x10308;
}  // namespace

Gt9895Touch::~Gt9895Touch() {
    if (dev_) {
        i2c_master_bus_rm_device(dev_);
        dev_ = nullptr;
    }
}

esp_err_t Gt9895Touch::init(i2c_master_bus_handle_t bus, Xl95x5* host_expander, uint8_t addr) {
    if (dev_) return ESP_OK;

    if (host_expander && host_expander->is_ready()) {
        host_expander->config_output(p4_pins::kXlTouchRst, false);
        vTaskDelay(pdMS_TO_TICKS(30));
        host_expander->write_pin(p4_pins::kXlTouchRst, true);
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    esp_err_t err = i2c_master_probe(bus, addr, 50);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "GT9895 not detected at 0x%02X (%s)", addr, esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address = addr;
    cfg.scl_speed_hz = 400000;
    err = i2c_master_bus_add_device(bus, &cfg, &dev_);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "GT9895 touch controller ready at 0x%02X", addr);
    }
    return err;
}

esp_err_t Gt9895Touch::read_reg(uint32_t reg, uint8_t* dst, size_t len) {
    if (!dev_) return ESP_ERR_INVALID_STATE;
    uint8_t addr_be[4] = {
        static_cast<uint8_t>((reg >> 24) & 0xFF),
        static_cast<uint8_t>((reg >> 16) & 0xFF),
        static_cast<uint8_t>((reg >> 8) & 0xFF),
        static_cast<uint8_t>(reg & 0xFF),
    };
    return i2c_master_transmit_receive(dev_, addr_be, sizeof(addr_be), dst, len, 30);
}

esp_err_t Gt9895Touch::write_reg(uint32_t reg, const uint8_t* src, size_t len) {
    if (!dev_ || len > 8) return ESP_ERR_INVALID_ARG;
    uint8_t buf[12];
    buf[0] = static_cast<uint8_t>((reg >> 24) & 0xFF);
    buf[1] = static_cast<uint8_t>((reg >> 16) & 0xFF);
    buf[2] = static_cast<uint8_t>((reg >> 8) & 0xFF);
    buf[3] = static_cast<uint8_t>(reg & 0xFF);
    for (size_t i = 0; i < len; ++i) buf[4 + i] = src[i];
    return i2c_master_transmit(dev_, buf, 4 + len, 30);
}

bool Gt9895Touch::read(TouchPoint* out) {
    if (!out) return false;
    out->pressed = false;
    if (!dev_) return false;

    uint8_t hdr[16] = {};
    if (read_reg(kRegTouchEvent, hdr, sizeof(hdr)) != ESP_OK) {
        return false;
    }

    uint8_t event_status = hdr[0];
    uint8_t touch_num = hdr[2] & 0x0F;
    if ((event_status & 0x80) == 0) {
        return false;
    }

    // Clear touch ready status bit
    uint8_t zero = 0;
    write_reg(kRegTouchEvent, &zero, 1);

    if (touch_num == 0) {
        return false;
    }

    // First touch point starts at offset 8: [id_flags, reserved, x_lo, x_hi, y_lo, y_hi, w_lo, w_hi]
    uint16_t raw_x = static_cast<uint16_t>(hdr[10]) | (static_cast<uint16_t>(hdr[11]) << 8);
    uint16_t raw_y = static_cast<uint16_t>(hdr[12]) | (static_cast<uint16_t>(hdr[13]) << 8);

    int mapped_x = (static_cast<int>(raw_x) * p4_pins::kDisplayWidth) / p4_pins::kTouchRawWidth;
    int mapped_y = (static_cast<int>(raw_y) * p4_pins::kDisplayHeight) / p4_pins::kTouchRawHeight;

    out->x = static_cast<int16_t>(std::clamp(mapped_x, 0, p4_pins::kDisplayWidth - 1));
    out->y = static_cast<int16_t>(std::clamp(mapped_y, 0, p4_pins::kDisplayHeight - 1));
    out->pressed = true;
    return true;
}
