#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "radio/radio_types.h"
#include "usb/usb_host.h"
#include <atomic>
#include <cstdint>

// Native ESP32-P4 USB Host HackRF One RX Backend (1 MHz - 6 GHz).
// - Lazily installs USB Host ONLY when selected.
// - Forces RF Amp (AMP_ENABLE=0) and Antenna Bias-T (ANTENNA_ENABLE=0) OFF
//   by default to cut ~80 mA off the USB bus draw!
// - Uses minimum power-safe 2 Msps sample rate by default.
class RadioHackRf final : public IRadioBackend {
public:
    RadioId id() const override { return RadioId::kUsbHackRf; }
    RadioCaps caps() const override {
        return {"HackRF", "USB HackRF One (RX Only)", 1000000ULL, 6000000000ULL, true, true, 350};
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
    static void usb_daemon_task(void* arg);
    static void usb_client_task(void* arg);
    static void client_event_cb(const usb_host_client_event_msg_t* msg, void* arg);
    static void ctrl_xfer_cb(usb_transfer_t* xfer);
    static void bulk_xfer_cb(usb_transfer_t* xfer);

    esp_err_t vendor_req(uint8_t bm_req_type, uint8_t req, uint16_t val, uint16_t idx, uint8_t* data, uint16_t len);

    bool usb_installed_ = false;
    bool powered_ = false;
    std::atomic<bool> streaming_{false};
    std::atomic<bool> usb_running_{false};
    std::atomic<bool> dev_found_{false};
    uint8_t dev_addr_ = 0;

    usb_host_client_handle_t client_hdl_ = nullptr;
    usb_device_handle_t dev_hdl_ = nullptr;
    TaskHandle_t daemon_task_ = nullptr;
    TaskHandle_t client_task_ = nullptr;
    SemaphoreHandle_t dev_ready_sem_ = nullptr;
    SemaphoreHandle_t ctrl_done_sem_ = nullptr;
    usb_transfer_t* ctrl_xfer_ = nullptr;
    usb_transfer_t* bulk_xfers_[4] = {};
    esp_err_t last_ctrl_status_ = ESP_OK;

    uint64_t center_freq_hz_ = 433920000ULL;
    uint32_t sample_rate_hz_ = 2000000;
    int gain_db_ = 24;
    RadioDataCallback cb_;
    char status_[96] = "HackRF OFF";
};
