#pragma once

#include "board/xl95x5.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include <cstdint>

enum class KeyCode : uint16_t {
    kNone = 0,
    kEsc = 0x1B,
    kEnter = '\r',
    kBackspace = 0x08,
    kTab = '\t',
    kSpace = ' ',
    kUp = 0x101,
    kDown = 0x102,
    kLeft = 0x103,
    kRight = 0x104,
    kF1 = 0x111,
    kF2 = 0x112,
    kF3 = 0x113,
    kF4 = 0x114,
    kF5 = 0x115,
    kF6 = 0x116,
    kF7 = 0x117,
    kF8 = 0x118,
    kF9 = 0x119,
    kF10 = 0x11A,
    kF11 = 0x11B,
    kRecord = 0x120,
    kShift = 0x130,
    kFn = 0x131,
    kCtrl = 0x132,
    kAlt = 0x133,
};

struct KeyEvent {
    bool valid = false;
    bool pressed = false;
    KeyCode code = KeyCode::kNone;
    char ascii = 0;
};

// TCA8418 I2C Matrix Keyboard (addr 0x34) + SY7200A LEDC Backlight (GPIO47)
class Tca8418Keyboard {
public:
    ~Tca8418Keyboard();
    esp_err_t init(i2c_master_bus_handle_t kbd_bus, Xl95x5* kbd_expander);
    bool is_ready() const { return dev_ != nullptr; }

    // Poll one queued event from the TCA8418 hardware 10-entry FIFO
    bool poll_event(KeyEvent* out);

    // SY7200A keyboard backlight duty (0..100%). Always starts at 0% for power savings.
    esp_err_t set_backlight_percent(uint8_t percent);
    uint8_t backlight_percent() const { return backlight_pct_; }

private:
    esp_err_t write_reg(uint8_t reg, uint8_t val);
    esp_err_t read_reg(uint8_t reg, uint8_t* val);

    i2c_master_dev_handle_t dev_ = nullptr;
    bool backlight_ready_ = false;
    uint8_t backlight_pct_ = 0;
    bool shift_held_ = false;
    bool fn_held_ = false;
};
