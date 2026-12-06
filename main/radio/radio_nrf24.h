#pragma once

#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "power/power_governor.h"
#include "radio/radio_types.h"
#include <atomic>
#include <cstdint>

// Keyboard Expansion T-MixRF nRF24L01+ 2.4 GHz 126-Channel Spectrum Scanner (~13 mA).
class RadioNrf24 final : public IRadioBackend {
public:
    void attach(spi_host_device_t host, PowerGovernor* power_gov);

    RadioId id() const override { return RadioId::kKbdNrf24; }
    RadioCaps caps() const override {
        return {"nRF24", "Keyboard nRF24L01+ 2.4G", 2400000000ULL, 2525000000ULL, false, false, 14};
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

private:
    esp_err_t write_reg(uint8_t reg, uint8_t val);
    esp_err_t read_reg(uint8_t reg, uint8_t* val);

    static void rx_task_trampoline(void* arg);
    void rx_task_loop();

    spi_host_device_t spi_host_ = SPI2_HOST;
    spi_device_handle_t spi_dev_ = nullptr;
    PowerGovernor* power_gov_ = nullptr;

    bool powered_ = false;
    std::atomic<bool> streaming_{false};
    TaskHandle_t rx_task_ = nullptr;
    RadioDataCallback cb_;
    char status_[96] = "nRF24 OFF";
};
