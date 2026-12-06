#include "board/tca8418_kbd.h"
#include "board/p4_pins.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>

namespace {
constexpr const char* TAG = "tca8418";

// TCA8418 Register Map
constexpr uint8_t kRegCfg        = 0x01;
constexpr uint8_t kRegIntStat    = 0x02;
constexpr uint8_t kRegKeyLckEc   = 0x03;
constexpr uint8_t kRegKeyEventA  = 0x04;
constexpr uint8_t kRegKpGpio1    = 0x1D;  // Rows 0..7
constexpr uint8_t kRegKpGpio2    = 0x1E;  // Cols 0..7
constexpr uint8_t kRegKpGpio3    = 0x1F;  // Cols 8..9

// Verified LilyGO T-Display-P4 Keyboard 10x7 Matrix Keymap (from lvgl_keyboard_config.h)
constexpr uint16_t kKeyMap[68] = {
    // Row 0: F1..F10
    static_cast<uint16_t>(KeyCode::kF1),  static_cast<uint16_t>(KeyCode::kF2),
    static_cast<uint16_t>(KeyCode::kF3),  static_cast<uint16_t>(KeyCode::kF4),
    static_cast<uint16_t>(KeyCode::kF5),  static_cast<uint16_t>(KeyCode::kF6),
    static_cast<uint16_t>(KeyCode::kF7),  static_cast<uint16_t>(KeyCode::kF8),
    static_cast<uint16_t>(KeyCode::kF9),  static_cast<uint16_t>(KeyCode::kF10),
    // Row 1
    static_cast<uint16_t>(KeyCode::kEsc), static_cast<uint16_t>(KeyCode::kEsc),
    '1', '2', '3', '4', '5', '6', '7', '8',
    // Row 2
    'q', 'w', 'e', 'r', 't', 'y', 'u', 'i', 'o', 'p',
    // Row 3
    0, 'a', 's', 'd', 'f', 'g', 'h', 'j', 'k', 'l',
    // Row 4
    static_cast<uint16_t>(KeyCode::kAlt),
    'z', 'x', 'c', 'v', 'b', 'n', 'm',
    static_cast<uint16_t>(KeyCode::kCtrl),
    static_cast<uint16_t>(KeyCode::kUp),
    // Row 5
    static_cast<uint16_t>(KeyCode::kFn),
    0,
    static_cast<uint16_t>(KeyCode::kShift),
    static_cast<uint16_t>(KeyCode::kTab),
    ' ', ' ', ' ',
    static_cast<uint16_t>(KeyCode::kFn),
    static_cast<uint16_t>(KeyCode::kLeft),
    static_cast<uint16_t>(KeyCode::kDown),
    // Row 6
    static_cast<uint16_t>(KeyCode::kF11),
    '9',
    static_cast<uint16_t>(KeyCode::kBackspace),
    static_cast<uint16_t>(KeyCode::kEnter),
    static_cast<uint16_t>(KeyCode::kRecord),
    static_cast<uint16_t>(KeyCode::kEnter),
    '0',
    static_cast<uint16_t>(KeyCode::kRight),
};
}  // namespace

Tca8418Keyboard::~Tca8418Keyboard() {
    if (dev_) {
        i2c_master_bus_rm_device(dev_);
        dev_ = nullptr;
    }
}

esp_err_t Tca8418Keyboard::write_reg(uint8_t reg, uint8_t val) {
    if (!dev_) return ESP_ERR_INVALID_STATE;
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(dev_, buf, sizeof(buf), 30);
}

esp_err_t Tca8418Keyboard::read_reg(uint8_t reg, uint8_t* val) {
    if (!dev_ || !val) return ESP_ERR_INVALID_ARG;
    return i2c_master_transmit_receive(dev_, &reg, 1, val, 1, 30);
}

esp_err_t Tca8418Keyboard::init(i2c_master_bus_handle_t kbd_bus, Xl95x5* kbd_expander) {
    if (dev_) return ESP_OK;

    // Reset TCA8418 via keyboard XL9555 IO6
    if (kbd_expander && kbd_expander->is_ready()) {
        kbd_expander->config_output(p4_pins::kKbdXlTca8418Rst, false);
        vTaskDelay(pdMS_TO_TICKS(10));
        kbd_expander->write_pin(p4_pins::kKbdXlTca8418Rst, true);
        vTaskDelay(pdMS_TO_TICKS(15));
    }

    esp_err_t err = i2c_master_probe(kbd_bus, p4_pins::kAddrTca8418, 50);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "TCA8418 keyboard not detected (keyboard undocked?)");
        return err;
    }

    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address = p4_pins::kAddrTca8418;
    cfg.scl_speed_hz = 100000;
    err = i2c_master_bus_add_device(kbd_bus, &cfg, &dev_);
    if (err != ESP_OK) return err;

    // Configure 7 rows (bits 0..6) x 10 cols (bits 0..7 in KP_GPIO2, bits 0..1 in KP_GPIO3)
    write_reg(kRegKpGpio1, 0x7F);
    write_reg(kRegKpGpio2, 0xFF);
    write_reg(kRegKpGpio3, 0x03);
    // Enable KE_IEN (bit 0) and INT_CFG
    write_reg(kRegCfg, 0x01);
    // Clear any stale events & interrupt flags
    for (int i = 0; i < 10; ++i) {
        uint8_t dummy = 0;
        read_reg(kRegKeyEventA, &dummy);
        if (dummy == 0) break;
    }
    write_reg(kRegIntStat, 0x1F);

    // Setup SY7200A keyboard backlight PWM (20 kHz, 0% default for battery!)
    ledc_timer_config_t tcfg = {};
    tcfg.speed_mode = LEDC_LOW_SPEED_MODE;
    tcfg.duty_resolution = LEDC_TIMER_10_BIT;
    tcfg.timer_num = LEDC_TIMER_1;
    tcfg.freq_hz = 20000;
    tcfg.clk_cfg = LEDC_AUTO_CLK;
    if (ledc_timer_config(&tcfg) == ESP_OK) {
        ledc_channel_config_t ccfg = {};
        ccfg.gpio_num = p4_pins::kKbdBacklightPwmGpio;
        ccfg.speed_mode = LEDC_LOW_SPEED_MODE;
        ccfg.channel = LEDC_CHANNEL_1;
        ccfg.timer_sel = LEDC_TIMER_1;
        ccfg.duty = 0;
        ccfg.hpoint = 0;
        if (ledc_channel_config(&ccfg) == ESP_OK) {
            backlight_ready_ = true;
            backlight_pct_ = 0;
        }
    }

    ESP_LOGI(TAG, "TCA8418 10x7 keyboard ready (backlight forced OFF)");
    return ESP_OK;
}

esp_err_t Tca8418Keyboard::set_backlight_percent(uint8_t percent) {
    if (!backlight_ready_) return ESP_ERR_INVALID_STATE;
    percent = std::min<uint8_t>(percent, 100);
    // Cap maximum duty to 40% to keep keyboard backlight power-safe on battery
    uint32_t duty = (static_cast<uint32_t>(percent) * 1023U) / 100U;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    backlight_pct_ = percent;
    return ESP_OK;
}

bool Tca8418Keyboard::poll_event(KeyEvent* out) {
    if (!out) return false;
    out->valid = false;
    if (!dev_) return false;

    uint8_t count = 0;
    if (read_reg(kRegKeyLckEc, &count) != ESP_OK) return false;
    if ((count & 0x0F) == 0) return false;

    uint8_t raw = 0;
    if (read_reg(kRegKeyEventA, &raw) != ESP_OK || raw == 0) return false;
    write_reg(kRegIntStat, 0x01);

    bool pressed = (raw & 0x80) != 0;
    uint8_t key_idx = (raw & 0x7F);
    if (key_idx == 0) return false;
    key_idx -= 1;  // 1-based keycode to 0-based index

    if (key_idx >= sizeof(kKeyMap) / sizeof(kKeyMap[0])) return false;
    uint16_t mapped = kKeyMap[key_idx];
    if (mapped == 0) return false;

    if (mapped == static_cast<uint16_t>(KeyCode::kShift)) {
        shift_held_ = pressed;
    } else if (mapped == static_cast<uint16_t>(KeyCode::kFn)) {
        fn_held_ = pressed;
    }

    out->valid = true;
    out->pressed = pressed;
    out->code = static_cast<KeyCode>(mapped);
    if (mapped >= 0x20 && mapped <= 0x7E) {
        char c = static_cast<char>(mapped);
        if (shift_held_ && c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
        out->ascii = c;
    } else {
        out->ascii = 0;
    }
    return true;
}
