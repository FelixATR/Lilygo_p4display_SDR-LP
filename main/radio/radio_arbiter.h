#pragma once

#include "board/xl95x5.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "power/power_governor.h"
#include "radio/radio_cc1101.h"
#include "radio/radio_hackrf.h"
#include "radio/radio_lora.h"
#include "radio/radio_nrf24.h"
#include "radio/radio_rtlsdr.h"
#include "radio/radio_types.h"
#include <cstdint>

// Enforces STRICT single-active-radio mutual exclusion for battery safety.
// Never allows two radios to be powered or initialized simultaneously.
class RadioArbiter {
public:
    esp_err_t init(PowerGovernor* power_gov);

    // Switch exclusively to `target`: cleanly stops & power-gates the previous
    // radio, settles rails, checks BQ27220 headroom, then powers on `target`.
    esp_err_t select_radio(RadioId target, RadioDataCallback cb);

    // Emergency park called by PowerGovernor on brownout threat or Esc key
    void park_all(const char* reason);

    // Forward tuning/gain/rate controls to the currently active radio
    esp_err_t set_frequency(uint64_t freq_hz);
    esp_err_t set_sample_rate(uint32_t rate_hz);
    esp_err_t set_gain_db(int gain_db);

    RadioId active_id() const { return active_id_; }
    RadioCaps active_caps() const;
    uint64_t frequency_hz() const { return freq_hz_; }
    uint32_t sample_rate_hz() const { return sample_rate_hz_; }
    int gain_db() const { return gain_db_; }
    const char* status_message() const { return status_msg_; }

    // Direct access to CC1101 OOK pulse capture for Sub-GHz .sub recorder
    RadioCc1101* cc1101() { return &cc1101_; }
    RadioLora* lora() { return &lora_; }

    static const char* radio_name(RadioId id);

private:
    IRadioBackend* backend_for(RadioId id);

    PowerGovernor* power_gov_ = nullptr;
    SemaphoreHandle_t lock_ = nullptr;
    bool spi_initialized_ = false;

    RadioLora lora_;
    RadioCc1101 cc1101_;
    RadioNrf24 nrf24_;
    RadioRtlSdr rtlsdr_;
    RadioHackRf hackrf_;

    RadioId active_id_ = RadioId::kOff;
    RadioDataCallback active_cb_;
    uint64_t freq_hz_ = 433920000ULL;
    uint32_t sample_rate_hz_ = 1024000;
    int gain_db_ = 28;
    char status_msg_[96] = "Standby — All radios OFF (0 RF mA)";
};
