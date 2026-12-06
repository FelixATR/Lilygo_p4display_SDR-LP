#include "radio/radio_arbiter.h"
#include "board/p4_pins.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/task.h"
#include <cstdio>

namespace {
constexpr const char* TAG = "radio_arbiter";
}  // namespace

const char* RadioArbiter::radio_name(RadioId id) {
    switch (id) {
        case RadioId::kOff:         return "OFF";
        case RadioId::kOnboardLora: return "LoRa";
        case RadioId::kKbdCc1101:   return "CC1101";
        case RadioId::kKbdNrf24:    return "nRF24";
        case RadioId::kUsbRtlSdr:   return "RTL-SDR";
        case RadioId::kUsbHackRf:   return "HackRF";
        default:                    return "?";
    }
}

esp_err_t RadioArbiter::init(PowerGovernor* power_gov) {
    power_gov_ = power_gov;
    lock_ = xSemaphoreCreateMutex();
    if (!lock_) return ESP_ERR_NO_MEM;

    // Drive all shared SPI chip-select lines HIGH so no unselected radio drives MISO
    const int cs_pins[] = {
        p4_pins::kLoraCs,
        p4_pins::kCc1101Cs,
        p4_pins::kNrf24Cs,
        p4_pins::kSt25Cs,
    };
    for (int pin : cs_pins) {
        gpio_config_t gc = {};
        gc.pin_bit_mask = (1ULL << pin);
        gc.mode = GPIO_MODE_OUTPUT;
        gc.pull_up_en = GPIO_PULLUP_ENABLE;
        gpio_config(&gc);
        gpio_set_level(static_cast<gpio_num_t>(pin), 1);
    }

    // Initialize shared SPI2_HOST bus once
    spi_bus_config_t bus_cfg = {};
    bus_cfg.sclk_io_num = p4_pins::kSpiSclk;
    bus_cfg.mosi_io_num = p4_pins::kSpiMosi;
    bus_cfg.miso_io_num = p4_pins::kSpiMiso;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = 4096;
    esp_err_t err = spi_bus_initialize(p4_pins::kRadioSpiHost, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Shared SPI2_HOST init failed: %s", esp_err_to_name(err));
        return err;
    }
    spi_initialized_ = true;

    // Attach platform handles to each radio backend (NONE are powered on yet!)
    lora_.attach(p4_pins::kRadioSpiHost, power_gov_->host_expander());
    cc1101_.attach(p4_pins::kRadioSpiHost, power_gov_);
    nrf24_.attach(p4_pins::kRadioSpiHost, power_gov_);

    ESP_LOGI(TAG, "RadioArbiter ready (active=OFF; strict single-radio mutual exclusion enabled)");
    return ESP_OK;
}

IRadioBackend* RadioArbiter::backend_for(RadioId id) {
    switch (id) {
        case RadioId::kOnboardLora: return &lora_;
        case RadioId::kKbdCc1101:   return &cc1101_;
        case RadioId::kKbdNrf24:    return &nrf24_;
        case RadioId::kUsbRtlSdr:   return &rtlsdr_;
        case RadioId::kUsbHackRf:   return &hackrf_;
        default:                    return nullptr;
    }
}

RadioCaps RadioArbiter::active_caps() const {
    if (active_id_ == RadioId::kOff) {
        return {"OFF", "Standby (All Radios OFF)", 0, 0, false, false, 0};
    }
    switch (active_id_) {
        case RadioId::kOnboardLora: return lora_.caps();
        case RadioId::kKbdCc1101:   return cc1101_.caps();
        case RadioId::kKbdNrf24:    return nrf24_.caps();
        case RadioId::kUsbRtlSdr:   return rtlsdr_.caps();
        case RadioId::kUsbHackRf:   return hackrf_.caps();
        default:                    return {"OFF", "Standby", 0, 0, false, false, 0};
    }
}

void RadioArbiter::park_all(const char* reason) {
    xSemaphoreTake(lock_, portMAX_DELAY);
    if (IRadioBackend* cur = backend_for(active_id_)) {
        cur->stop_rx();
        cur->power_off();
    }
    active_id_ = RadioId::kOff;
    snprintf(status_msg_, sizeof(status_msg_), "%s", reason ? reason : "Parked (All radios OFF)");
    xSemaphoreGive(lock_);
}

esp_err_t RadioArbiter::select_radio(RadioId target, RadioDataCallback cb) {
    xSemaphoreTake(lock_, portMAX_DELAY);

    // 1. Always tear down & power-gate the previous radio FIRST
    if (active_id_ != RadioId::kOff) {
        if (IRadioBackend* prev = backend_for(active_id_)) {
            ESP_LOGI(TAG, "Powering OFF previous radio: %s", radio_name(active_id_));
            prev->stop_rx();
            prev->power_off();
        }
        active_id_ = RadioId::kOff;
        // Let power rails fully settle before turning on another radio
        vTaskDelay(pdMS_TO_TICKS(80));
    }

    if (target == RadioId::kOff) {
        snprintf(status_msg_, sizeof(status_msg_), "Standby — All radios OFF (0 RF mA)");
        xSemaphoreGive(lock_);
        return ESP_OK;
    }

    IRadioBackend* next = backend_for(target);
    if (!next) {
        xSemaphoreGive(lock_);
        return ESP_ERR_INVALID_ARG;
    }

    // 2. Check live BQ27220 battery headroom BEFORE energizing next radio!
    RadioCaps caps = next->caps();
    char guard_reason[80] = {};
    if (power_gov_ && !power_gov_->has_headroom_for_radio(caps.requires_usb_vbus, guard_reason, sizeof(guard_reason))) {
        snprintf(status_msg_, sizeof(status_msg_), "Blocked %s: %s", caps.short_name, guard_reason);
        ESP_LOGW(TAG, "%s", status_msg_);
        xSemaphoreGive(lock_);
        return ESP_ERR_INVALID_STATE;
    }

    // 3. Pick a sensible default frequency inside the radio's band if current is out of range
    if (freq_hz_ < caps.min_freq_hz || freq_hz_ > caps.max_freq_hz) {
        if (target == RadioId::kKbdNrf24) {
            freq_hz_ = 2440000000ULL;
        } else if (target == RadioId::kUsbRtlSdr) {
            freq_hz_ = 100100000ULL;   // FM broadcast default
        } else if (target == RadioId::kUsbHackRf) {
            freq_hz_ = 433920000ULL;
        } else {
            freq_hz_ = 433920000ULL;
        }
    }

    // Low-power default sample rate for USB SDRs (250k or 1.024M in Normal, capped in Eco)
    uint32_t target_rate = sample_rate_hz_;
    if (caps.requires_usb_vbus) {
        if (power_gov_ && power_gov_->tier() == PowerTier::kEcoThrottle) {
            target_rate = (target == RadioId::kUsbRtlSdr) ? 256000 : 2000000;
        } else if (target == RadioId::kUsbRtlSdr && target_rate > 2048000) {
            target_rate = 1024000;
        } else if (target == RadioId::kUsbHackRf && target_rate < 2000000) {
            target_rate = 2000000;
        }
        sample_rate_hz_ = target_rate;
    }

    ESP_LOGI(TAG, "Powering ON radio: %s (typ ~%u mA)", caps.full_name, caps.typ_ma);
    if (power_gov_) power_gov_->note_radio_attempt(caps.short_name);
    esp_err_t err = next->power_on();
    if (err != ESP_OK) {
        snprintf(status_msg_, sizeof(status_msg_), "%s: %s", caps.short_name, next->status_text());
        next->power_off();
        xSemaphoreGive(lock_);
        return err;
    }

    next->set_frequency(freq_hz_);
    next->set_sample_rate(sample_rate_hz_);
    next->set_gain_db(gain_db_);

    active_cb_ = std::move(cb);
    err = next->start_rx(active_cb_);
    if (err != ESP_OK) {
        snprintf(status_msg_, sizeof(status_msg_), "%s RX err: %s", caps.short_name, next->status_text());
        next->power_off();
        xSemaphoreGive(lock_);
        return err;
    }

    active_id_ = target;
    snprintf(status_msg_, sizeof(status_msg_), "%s", next->status_text());
    xSemaphoreGive(lock_);
    return ESP_OK;
}

esp_err_t RadioArbiter::set_frequency(uint64_t freq_hz) {
    xSemaphoreTake(lock_, portMAX_DELAY);
    freq_hz_ = freq_hz;
    esp_err_t err = ESP_OK;
    if (IRadioBackend* cur = backend_for(active_id_)) {
        RadioCaps c = cur->caps();
        if (freq_hz_ < c.min_freq_hz) freq_hz_ = c.min_freq_hz;
        if (freq_hz_ > c.max_freq_hz) freq_hz_ = c.max_freq_hz;
        err = cur->set_frequency(freq_hz_);
    }
    xSemaphoreGive(lock_);
    return err;
}

esp_err_t RadioArbiter::set_sample_rate(uint32_t rate_hz) {
    xSemaphoreTake(lock_, portMAX_DELAY);
    sample_rate_hz_ = rate_hz;
    esp_err_t err = ESP_OK;
    if (IRadioBackend* cur = backend_for(active_id_)) {
        err = cur->set_sample_rate(rate_hz);
    }
    xSemaphoreGive(lock_);
    return err;
}

esp_err_t RadioArbiter::set_gain_db(int gain_db) {
    xSemaphoreTake(lock_, portMAX_DELAY);
    gain_db_ = gain_db;
    esp_err_t err = ESP_OK;
    if (IRadioBackend* cur = backend_for(active_id_)) {
        err = cur->set_gain_db(gain_db);
    }
    xSemaphoreGive(lock_);
    return err;
}
