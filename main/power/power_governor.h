#pragma once

#include "board/bq27220.h"
#include "board/es8311_audio.h"
#include "board/rm69a10_display.h"
#include "board/sgm38121.h"
#include "board/xl95x5.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_ldo_regulator.h"
#include <cstdint>
#include <functional>

enum class PowerTier : uint8_t {
    kNormal = 0,       // >= VBAT_ECO: normal configured brightness & sample rates
    kEcoThrottle = 1,  // VBAT_CRIT..VBAT_ECO: dim display, cap FPS & USB sample rate
    kBrownoutShield = 2, // < VBAT_CRIT or sharp sag: park active radio & mute audio!
};

struct RailStatus {
    bool v3v3_en = true;
    bool usb_phy_en = true;
    bool c6_en = false;
    bool eth_en = false;
    bool gps_en = false;
    bool camera_ldos_en = false;
    bool audio_en = false;
    bool sd_en = false;
    bool kbd_t_mix_rf_en = false;
    uint32_t expander_heals = 0;
    uint32_t brownout_saves = 0;
};

// Staggered Soft-Start Boot & Live BQ27220 Power Governor.
// Prevents the peak-draw boot loops seen on T-Display-P4 AMOLED + Keyboard on battery.
class PowerGovernor {
public:
    using ParkRadioCallback = std::function<void(const char* reason)>;

    esp_err_t init_buses_and_safe_rails();
    esp_err_t init_internal_ldos();
    esp_err_t init_keyboard_expander();

    // Register peripherals controlled by the governor for automatic load shedding
    void bind_peripherals(Rm69a10Display* display, Es8311Audio* audio, ParkRadioCallback park_cb);

    // Periodic poll (call at ~2 Hz from power monitor task)
    void tick();

    // Check whether battery has safe headroom before powering up a radio
    bool has_headroom_for_radio(bool is_usb_sdr, char* reason_buf, size_t reason_len) const;

    // Power-gate keyboard T-MixRF rail (CC1101 / nRF24 / ST25R3916)
    esp_err_t set_kbd_rf_power(bool enable);

    // Accessors
    i2c_master_bus_handle_t i2c_main() const { return i2c_main_; }
    i2c_master_bus_handle_t i2c_aux() const { return i2c_aux_; }
    i2c_master_bus_handle_t i2c_kbd() const { return i2c_kbd_; }
    Xl95x5* host_expander() { return &host_xl_; }
    Xl95x5* kbd_expander() { return kbd_xl_.is_ready() ? &kbd_xl_ : nullptr; }

    BatteryTelemetry telemetry() const { return last_batt_; }
    PowerTier tier() const { return tier_; }
    RailStatus rails() const { return rails_; }
    uint16_t peak_discharge_ma() const { return peak_discharge_ma_; }
    uint16_t min_voltage_mv() const { return min_voltage_mv_; }
    const char* last_event() const { return last_event_; }

    // Record attempted radio switch in RTC RAM so any unexpected reboot shows exact culprit!
    void note_radio_attempt(const char* radio_name);
    const char* last_reset_summary() const { return reset_summary_; }

    // Manual override to clear Brownout Shield once battery recovers or charger is attached
    void clear_shield_if_recovered();

private:
    void apply_cpu_pm_policy(int max_mhz);

    i2c_master_bus_handle_t i2c_main_ = nullptr;
    i2c_master_bus_handle_t i2c_aux_ = nullptr;
    i2c_master_bus_handle_t i2c_kbd_ = nullptr;

    Xl95x5 host_xl_;
    Xl95x5 kbd_xl_;
    Sgm38121 sgm38121_;
    Bq27220 bq27220_;

    esp_ldo_channel_handle_t ldo_mipi_ = nullptr;
    esp_ldo_channel_handle_t ldo_io_ = nullptr;

    Rm69a10Display* display_ = nullptr;
    Es8311Audio* audio_ = nullptr;
    ParkRadioCallback park_cb_;

    BatteryTelemetry last_batt_;
    uint16_t prev_voltage_mv_ = 0;
    bool prev_charging_ = true;
    uint16_t min_voltage_mv_ = 5000;
    uint16_t peak_discharge_ma_ = 0;
    PowerTier tier_ = PowerTier::kNormal;
    RailStatus rails_;
    uint8_t saved_brightness_ = 90;
    char last_event_[96] = "Staggered low-power boot OK";
    char reset_summary_[96] = "Reset: POWERON";
};
