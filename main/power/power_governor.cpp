#include "power/power_governor.h"
#include "board/p4_pins.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace {
constexpr const char* TAG = "power_gov";
constexpr uint32_t kRtcMagic = 0x53445234U;

struct RtcBootLog {
    uint32_t magic;
    uint16_t last_mv;
    int16_t  last_ma;
    char     last_radio[16];
};

RTC_NOINIT_ATTR RtcBootLog s_rtc_log;

const char* reset_reason_name(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:   return "POWERON/SAG";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_PANIC:     return "SW_PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "OTHER_WDT";
        case ESP_RST_SW:        return "SW_RESET";
        case ESP_RST_EXT:       return "EXT_RST";
        default:                return "OTHER";
    }
}
}  // namespace

void PowerGovernor::apply_cpu_pm_policy(int max_mhz) {
    // Dynamic CPU frequency scaling is intentionally disabled while MIPI-DSI + 200MHz PSRAM
    // is active to prevent PLL/DPI scanout glitches on battery transitions.
    (void)max_mhz;
}

esp_err_t PowerGovernor::init_buses_and_safe_rails() {
    // Capture hardware reset reason + previous RTC telemetry before overwriting
    esp_reset_reason_t rr = esp_reset_reason();
    if (s_rtc_log.magic == kRtcMagic) {
        snprintf(reset_summary_, sizeof(reset_summary_), "LastRst:%s (%s %umV %+dmA)",
                 reset_reason_name(rr), s_rtc_log.last_radio,
                 s_rtc_log.last_mv, s_rtc_log.last_ma);
    } else {
        snprintf(reset_summary_, sizeof(reset_summary_), "LastRst:%s (cold boot)", reset_reason_name(rr));
    }
    ESP_LOGI(TAG, "%s", reset_summary_);
    s_rtc_log.magic = kRtcMagic;
    snprintf(s_rtc_log.last_radio, sizeof(s_rtc_log.last_radio), "BOOT");
    s_rtc_log.last_mv = 0;
    s_rtc_log.last_ma = 0;

    // Start CPU at moderate frequency during boot to limit inrush (180 MHz = 360/2)
    apply_cpu_pm_policy(180);

    // 1. Main LP_I2C_NUM_0 (SDA=7, SCL=8): XL9535, BQ27220, GT9895, PCF8563
    i2c_master_bus_config_t main_cfg = {};
    main_cfg.i2c_port = p4_pins::kI2cMainPort;
    main_cfg.sda_io_num = static_cast<gpio_num_t>(p4_pins::kI2cMainSda);
    main_cfg.scl_io_num = static_cast<gpio_num_t>(p4_pins::kI2cMainScl);
    main_cfg.lp_source_clk = LP_I2C_SCLK_DEFAULT;
    main_cfg.glitch_ignore_cnt = 7;
    main_cfg.flags.enable_internal_pullup = true;
    esp_err_t err = i2c_new_master_bus(&main_cfg, &i2c_main_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LP_I2C_NUM_0 init failed: %s", esp_err_to_name(err));
        return err;
    }

    // 2. Host XL9535 Expander — PRELOAD ALL SAFE OUTPUTS BEFORE DIRECTION SWITCH!
    // Matches verified LilyGO V1.0 driver rules:
    //   - kXlPowerEn3v3  = 0 (active LOW, MUST stay ON)
    //   - kXlUsbPhyPwrEn = 1 (MUST stay ON — turning off leaks ~20 mA on ESP32-P4!)
    //   - kXlEsp32c6En   = 0 (HARD OFF — eliminates Wi-Fi/BLE inrush & rst:0x1)
    //   - kXlEthernetRst = 0 (held in reset)
    //   - kXlAudioPowerEn= 0 (amp OFF until user unmutes)
    //   - kXlGpsWakeUp   = 0 (GPS asleep)
    //   - kXlSdPowerEn   = 1 (active LOW, SD OFF until saving)
    //   - kXlRadioRst    = 0 (onboard LoRa held in reset until selected)
    if (host_xl_.init(i2c_main_, p4_pins::kAddrXl9535Host) == ESP_OK) {
        // Preload outputs first
        host_xl_.write_pin(p4_pins::kXlPowerEn3v3,   false);
        host_xl_.write_pin(p4_pins::kXlSky13453Vctl, true);
        host_xl_.write_pin(p4_pins::kXlScreenRst,    true);
        host_xl_.write_pin(p4_pins::kXlTouchRst,     true);
        host_xl_.write_pin(p4_pins::kXlEthernetRst,  false);
        host_xl_.write_pin(p4_pins::kXlAudioPowerEn, false);
        host_xl_.write_pin(p4_pins::kXlUsbPhyPwrEn,  true);
        host_xl_.write_pin(p4_pins::kXlGpsWakeUp,    false);
        host_xl_.write_pin(p4_pins::kXlEsp32c6En,    false);
        host_xl_.write_pin(p4_pins::kXlSdPowerEn,    true);
        host_xl_.write_pin(p4_pins::kXlRadioRst,     false);

        // Now switch directions safely
        host_xl_.set_direction(p4_pins::kXlPowerEn3v3,   true);
        host_xl_.set_direction(p4_pins::kXlSky13453Vctl, true);
        host_xl_.set_direction(p4_pins::kXlScreenRst,    true);
        host_xl_.set_direction(p4_pins::kXlTouchRst,     true);
        host_xl_.set_direction(p4_pins::kXlTouchInt,     false);
        host_xl_.set_direction(p4_pins::kXlEthernetRst,  true);
        host_xl_.set_direction(p4_pins::kXlAudioPowerEn, true);
        host_xl_.set_direction(p4_pins::kXlIcmInt,       false);
        host_xl_.set_direction(p4_pins::kXlUsbPhyPwrEn,  true);
        host_xl_.set_direction(p4_pins::kXlGpsWakeUp,    true);
        host_xl_.set_direction(p4_pins::kXlRtcInt,       false);
        host_xl_.set_direction(p4_pins::kXlC6WakeUp,     false);
        host_xl_.set_direction(p4_pins::kXlEsp32c6En,    true);
        host_xl_.set_direction(p4_pins::kXlSdPowerEn,    true);
        host_xl_.set_direction(p4_pins::kXlRadioRst,     true);
        host_xl_.set_direction(p4_pins::kXlRadioDio1,    false);

        ESP_LOGI(TAG, "Host XL9535 safe low-power rail map applied (C6/Eth/GPS/Audio/SD/LoRa OFF)");
    }

    // Settle delay after rail shutoff before probing fuel gauge & aux bus
    vTaskDelay(pdMS_TO_TICKS(50));

    // 3. BQ27220 Battery Fuel Gauge
    if (bq27220_.init(i2c_main_, p4_pins::kAddrBq27220) == ESP_OK) {
        bq27220_.sample(&last_batt_);
        if (last_batt_.valid) {
            prev_voltage_mv_ = last_batt_.voltage_mv;
            min_voltage_mv_ = last_batt_.voltage_mv;
        }
    }

    // 4. Aux I2C_NUM_1 (SDA=20, SCL=21): SGM38121 + ES8311
    i2c_master_bus_config_t aux_cfg = {};
    aux_cfg.i2c_port = p4_pins::kI2cAuxPort;
    aux_cfg.sda_io_num = static_cast<gpio_num_t>(p4_pins::kI2cAuxSda);
    aux_cfg.scl_io_num = static_cast<gpio_num_t>(p4_pins::kI2cAuxScl);
    aux_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    aux_cfg.glitch_ignore_cnt = 7;
    aux_cfg.flags.enable_internal_pullup = true;
    if (i2c_new_master_bus(&aux_cfg, &i2c_aux_) == ESP_OK) {
        // Immediately shut down all camera LDO rails on SGM38121
        sgm38121_.init_and_disable_all(i2c_aux_, p4_pins::kAddrSgm38121);
    }

    vTaskDelay(pdMS_TO_TICKS(40));
    return ESP_OK;
}

esp_err_t PowerGovernor::init_internal_ldos() {
    // Staggered internal ESP32-P4 LDO enable (matches LilyGO V1.0 InitPower):
    //   Channel 3 -> 2500 mV (MIPI-DSI PHY)
    //   Channel 4 -> 3300 mV (SDIO / I/O rail)
    esp_ldo_channel_config_t ldo3 = {};
    ldo3.chan_id = 3;
    ldo3.voltage_mv = 2500;
    esp_err_t err = esp_ldo_acquire_channel(&ldo3, &ldo_mipi_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LDO ch3 (2.5V MIPI) failed: %s", esp_err_to_name(err));
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(30));

    esp_ldo_channel_config_t ldo4 = {};
    ldo4.chan_id = 4;
    ldo4.voltage_mv = 3300;
    err = esp_ldo_acquire_channel(&ldo4, &ldo_io_);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "LDO ch4 (3.3V IO) warning: %s", esp_err_to_name(err));
    }
    vTaskDelay(pdMS_TO_TICKS(30));

    // Allow full 360 MHz headroom when DSP needs it (still scales down when idle)
    apply_cpu_pm_policy(360);
    return ESP_OK;
}

esp_err_t PowerGovernor::init_keyboard_expander() {
    i2c_master_bus_config_t kbd_cfg = {};
    kbd_cfg.i2c_port = p4_pins::kI2cKbdPort;
    kbd_cfg.sda_io_num = static_cast<gpio_num_t>(p4_pins::kI2cKbdSda);
    kbd_cfg.scl_io_num = static_cast<gpio_num_t>(p4_pins::kI2cKbdScl);
    kbd_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    kbd_cfg.glitch_ignore_cnt = 7;
    kbd_cfg.flags.enable_internal_pullup = true;

    esp_err_t err = i2c_new_master_bus(&kbd_cfg, &i2c_kbd_);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Keyboard I2C_NUM_0 init failed: %s", esp_err_to_name(err));
        return err;
    }

    if (kbd_xl_.init(i2c_kbd_, p4_pins::kAddrXl9555Kbd) == ESP_OK) {
        // Preload T-MixRF OFF and all 3 keyboard LEDs OFF!
        kbd_xl_.config_output(p4_pins::kKbdXlTMixRfEn,  false);
        kbd_xl_.config_output(p4_pins::kKbdXlCc1101Sw0, true);
        kbd_xl_.config_output(p4_pins::kKbdXlCc1101Sw1, false);
        kbd_xl_.config_output(p4_pins::kKbdXlLed1,      false);
        kbd_xl_.config_output(p4_pins::kKbdXlLed2,      false);
        kbd_xl_.config_output(p4_pins::kKbdXlLed3,      false);
        rails_.kbd_t_mix_rf_en = false;
        ESP_LOGI(TAG, "Keyboard XL9555 ready (T-MixRF power-gated OFF, LEDs OFF)");
        return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}

void PowerGovernor::bind_peripherals(Rm69a10Display* display, Es8311Audio* audio, ParkRadioCallback park_cb) {
    display_ = display;
    audio_ = audio;
    park_cb_ = std::move(park_cb);
    if (display_) saved_brightness_ = display_->brightness();
}

esp_err_t PowerGovernor::set_kbd_rf_power(bool enable) {
    if (!kbd_xl_.is_ready()) return ESP_ERR_NOT_SUPPORTED;
    esp_err_t err = kbd_xl_.write_pin(p4_pins::kKbdXlTMixRfEn, enable);
    if (err == ESP_OK) {
        rails_.kbd_t_mix_rf_en = enable;
        vTaskDelay(pdMS_TO_TICKS(enable ? 40 : 20));
    }
    return err;
}

bool PowerGovernor::has_headroom_for_radio(bool is_usb_sdr, char* reason_buf, size_t reason_len) const {
    if (tier_ == PowerTier::kBrownoutShield) {
        if (reason_buf) snprintf(reason_buf, reason_len, "Battery shield active (%u mV)", last_batt_.voltage_mv);
        return false;
    }
    if (last_batt_.valid && !last_batt_.charging) {
        uint16_t min_req = is_usb_sdr ? (CONFIG_SDRLP_VBAT_ECO_MV) : (CONFIG_SDRLP_VBAT_CRITICAL_MV + 30);
        if (last_batt_.voltage_mv > 2000 && last_batt_.voltage_mv < min_req) {
            if (reason_buf) {
                snprintf(reason_buf, reason_len, "Low VBAT (%u mV < %u mV)", last_batt_.voltage_mv, min_req);
            }
            return false;
        }
    }
    return true;
}

void PowerGovernor::note_radio_attempt(const char* radio_name) {
    s_rtc_log.magic = kRtcMagic;
    snprintf(s_rtc_log.last_radio, sizeof(s_rtc_log.last_radio), "%s", radio_name ? radio_name : "?");
    s_rtc_log.last_mv = last_batt_.voltage_mv;
    s_rtc_log.last_ma = last_batt_.current_ma;
}

void PowerGovernor::clear_shield_if_recovered() {
    if (!last_batt_.valid || last_batt_.voltage_mv >= CONFIG_SDRLP_VBAT_CRITICAL_MV + 120 || last_batt_.charging) {
        tier_ = PowerTier::kNormal;
        if (display_ && display_->is_ready()) {
            display_->request_brightness(saved_brightness_);
        }
        snprintf(last_event_, sizeof(last_event_), "Power normal (%u mV)", last_batt_.voltage_mv);
    }
}

void PowerGovernor::tick() {
    // 1. Heal XL9535 register drift if any glitch happened (Issue #38 protection)
    bool healed = false;
    if (host_xl_.is_ready() && host_xl_.verify_and_heal(&healed) == ESP_OK && healed) {
        rails_.expander_heals++;
        if (display_ && display_->is_ready()) {
            // Defer DBI panel re-init to ui_loop (NEVER touch MIPI-DSI from pwr_gov!)
            display_->request_reinit();
        }
        snprintf(last_event_, sizeof(last_event_), "Healed XL9535 expander glitch (#%lu)",
                 static_cast<unsigned long>(rails_.expander_heals));
    }

    // 2. Sync live rail indicators
    rails_.audio_en = (audio_ && audio_->is_enabled());

    // 3. Poll BQ27220 battery fuel gauge
    BatteryTelemetry t;
    if (!bq27220_.is_ready() || bq27220_.sample(&t) != ESP_OK || !t.valid) {
        return;
    }

    // Sanity check: ignore bogus 0 mV readings if battery is disconnected on bench USB
    const bool on_battery_cell = (t.voltage_mv >= 2500 && t.voltage_mv <= 4500);
    if (on_battery_cell) {
        if (t.voltage_mv < min_voltage_mv_) min_voltage_mv_ = t.voltage_mv;
        if (t.current_ma < 0) {
            uint16_t draw = static_cast<uint16_t>(-t.current_ma);
            if (draw > peak_discharge_ma_) peak_discharge_ma_ = draw;
        }

        // Only detect sharp sag when ALREADY on battery (never on normal USB-unplug step!)
        int32_t dv = (prev_voltage_mv_ > 2500)
                         ? (static_cast<int32_t>(prev_voltage_mv_) - static_cast<int32_t>(t.voltage_mv))
                         : 0;
        const bool steady_batt = (!prev_charging_ && !t.charging);
        const bool sharp_sag = (steady_batt && dv > 260 && t.voltage_mv < 3550);
        const bool critical_v = (!t.charging && t.voltage_mv < CONFIG_SDRLP_VBAT_CRITICAL_MV);
        const bool eco_v = (!t.charging && t.voltage_mv < CONFIG_SDRLP_VBAT_ECO_MV);

        if (critical_v || sharp_sag) {
            if (tier_ != PowerTier::kBrownoutShield) {
                tier_ = PowerTier::kBrownoutShield;
                rails_.brownout_saves++;
                snprintf(last_event_, sizeof(last_event_),
                         "BROWNOUT SHIELD: %u mV (dv=%ld mV) -> radio parked",
                         t.voltage_mv, static_cast<long>(dv));
                ESP_LOGW(TAG, "%s", last_event_);
                if (audio_ && audio_->is_enabled()) audio_->disable();
                if (park_cb_) park_cb_(last_event_);
                if (display_ && display_->is_ready()) {
                    saved_brightness_ = std::max<uint8_t>(display_->brightness(), 40);
                    display_->request_brightness(32);
                }
            }
        } else if (eco_v) {
            if (tier_ == PowerTier::kNormal) {
                tier_ = PowerTier::kEcoThrottle;
                snprintf(last_event_, sizeof(last_event_), "ECO THROTTLE: %u mV -> dimming AMOLED", t.voltage_mv);
                ESP_LOGI(TAG, "%s", last_event_);
                if (display_ && display_->is_ready()) {
                    saved_brightness_ = display_->brightness();
                    if (display_->brightness() > 48) display_->request_brightness(48);
                }
            }
        } else if (tier_ == PowerTier::kBrownoutShield &&
                   (t.charging || t.voltage_mv >= CONFIG_SDRLP_VBAT_CRITICAL_MV + 100)) {
            tier_ = PowerTier::kNormal;
            if (display_ && display_->is_ready()) {
                display_->request_brightness(saved_brightness_);
            }
            snprintf(last_event_, sizeof(last_event_), "Shield cleared (%u mV)", t.voltage_mv);
        } else if (tier_ == PowerTier::kEcoThrottle &&
                   (t.charging || t.voltage_mv >= CONFIG_SDRLP_VBAT_ECO_MV + 80)) {
            tier_ = PowerTier::kNormal;
            if (display_ && display_->is_ready()) {
                display_->request_brightness(saved_brightness_);
            }
            snprintf(last_event_, sizeof(last_event_), "Power recovered (%u mV)", t.voltage_mv);
        }
        prev_voltage_mv_ = t.voltage_mv;
        prev_charging_ = t.charging;
    }

    last_batt_ = t;
    s_rtc_log.last_mv = t.voltage_mv;
    s_rtc_log.last_ma = t.current_ma;
}
