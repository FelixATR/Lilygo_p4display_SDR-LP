#pragma once

#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "power/power_governor.h"
#include "radio/radio_types.h"
#include <atomic>
#include <cstdint>

// Keyboard Expansion T-MixRF CC1101 Sub-GHz Backend (300-928 MHz).
// Automatically power-gates T_MIX_RF_EN (XL9555 IO0) and selects the right
// hardware RF switch filter path (315 / 433 / 868-915 MHz) via XL9555 IO1 & IO2.
// Also supports Flipper-compatible OOK pulse timing capture on GDO0 (GPIO 25).
class RadioCc1101 final : public IRadioBackend {
public:
    void attach(spi_host_device_t host, PowerGovernor* power_gov);

    RadioId id() const override { return RadioId::kKbdCc1101; }
    RadioCaps caps() const override {
        return {"CC1101", "Keyboard CC1101 Sub-GHz", 300000000ULL, 928000000ULL, false, false, 16};
    }

    esp_err_t power_on() override;
    esp_err_t power_off() override;
    esp_err_t set_frequency(uint64_t freq_hz) override;
    esp_err_t set_sample_rate(uint32_t rate_hz) override;
    esp_err_t set_gain_db(int gain_db) override;

    esp_err_t start_rx(RadioDataCallback cb) override;
    esp_err_t stop_rx() override;

    bool is_powered() const override { return powered_; }
    bool is_streaming() const override { return streaming_.load(); }
    const char* status_text() const override { return status_; }

    // Switch temporarily to OOK async pulse capture on GDO0 for Flipper .sub recording
    esp_err_t capture_ook_pulses(uint64_t freq_hz, int32_t* out_pulses_us, size_t max_pulses,
                                 size_t* out_count, uint32_t duration_ms = 1200);

private:
    esp_err_t strobe(uint8_t cmd);
    esp_err_t write_reg(uint8_t addr, uint8_t val);
    esp_err_t read_status(uint8_t addr, uint8_t* val);
    void select_rf_switch(uint64_t freq_hz);
    void tune_raw(uint64_t freq_hz);
    float read_rssi_dbm();

    static void rx_task_trampoline(void* arg);
    void rx_task_loop();

    spi_host_device_t spi_host_ = SPI2_HOST;
    spi_device_handle_t spi_dev_ = nullptr;
    PowerGovernor* power_gov_ = nullptr;

    bool powered_ = false;
    std::atomic<bool> streaming_{false};
    std::atomic<bool> capture_busy_{false};
    TaskHandle_t rx_task_ = nullptr;
    RadioDataCallback cb_;

    std::atomic<uint64_t> center_freq_hz_{433920000ULL};
    std::atomic<uint32_t> span_hz_{4000000};
    char status_[96] = "CC1101 OFF";
};
