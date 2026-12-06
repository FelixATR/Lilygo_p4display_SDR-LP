#pragma once

#include "board/xl95x5.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "radio/radio_types.h"
#include <atomic>
#include <cstdint>

enum class OnboardLoraChip : uint8_t {
    kUnknown = 0,
    kSx1262,
    kLr2021,
};

// Onboard LoRa Transceiver Backend (Auto-detects SX1262 vs LR2021 on SPI2).
// Ultra-low-power (~6-12 mA RX) battery-native spectrum sweep & FSK/LoRa monitor.
class RadioLora final : public IRadioBackend {
public:
    void attach(spi_host_device_t host, Xl95x5* host_expander);

    RadioId id() const override { return RadioId::kOnboardLora; }
    RadioCaps caps() const override;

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
    OnboardLoraChip chip_type() const { return chip_type_; }

private:
    bool wait_busy(uint32_t timeout_ms = 50);
    esp_err_t sx_cmd(uint8_t opcode, const uint8_t* tx, size_t tx_len, uint8_t* rx = nullptr, size_t rx_len = 0);
    esp_err_t sx_read_reg(uint16_t addr, uint8_t* dst, size_t len);
    esp_err_t sx_set_freq_hz(uint64_t freq_hz);
    float sx_read_rssi_dbm();

    static void rx_task_trampoline(void* arg);
    void rx_task_loop();

    spi_host_device_t spi_host_ = SPI2_HOST;
    spi_device_handle_t spi_dev_ = nullptr;
    Xl95x5* expander_ = nullptr;

    OnboardLoraChip chip_type_ = OnboardLoraChip::kUnknown;
    bool powered_ = false;
    std::atomic<bool> streaming_{false};
    TaskHandle_t rx_task_ = nullptr;
    RadioDataCallback cb_;

    std::atomic<uint64_t> center_freq_hz_{915000000ULL};
    std::atomic<uint32_t> span_hz_{4000000};
    char status_[96] = "LoRa idle";
};
