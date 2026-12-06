#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "radio/radio_types.h"
#include "usb/usb_host.h"
#include <atomic>
#include <cstdint>

// Native ESP32-P4 USB Host RTL-SDR Backend (RTL2832U + R820T2 / R828D).
// - Lazily installs USB Host ONLY when selected (0 mA overhead when parked).
// - Explicitly disables Bias-T and caps default rate to 1.024 Msps for lower draw.
// - Gracefully detects missing USB-A VBUS on T-Display-P4 V1.0 battery-only mode.
class RadioRtlSdr final : public IRadioBackend {
public:
    RadioId id() const override { return RadioId::kUsbRtlSdr; }
    RadioCaps caps() const override {
        return {"RTL-SDR", "USB RTL-SDR (RTL2832U/R820T2)", 24000000ULL, 1766000000ULL, true, true, 280};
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

    esp_err_t ctrl_transfer(uint8_t bm_req_type, uint8_t req, uint16_t val, uint16_t idx, uint8_t* data, uint16_t len);
    esp_err_t rtl_write_reg(uint8_t block, uint16_t addr, uint16_t val, uint8_t len);
    esp_err_t rtl_read_reg(uint8_t block, uint16_t addr, uint8_t* dst, uint8_t len);
    esp_err_t rtl_demod_write(uint8_t page, uint16_t addr, uint16_t val, uint8_t len);
    esp_err_t rtl_i2c_repeater(bool on);
    esp_err_t r82xx_write(uint8_t reg, const uint8_t* vals, uint8_t len);
    esp_err_t r82xx_init();
    esp_err_t r82xx_set_freq(uint32_t freq_hz);
    esp_err_t r82xx_set_gain(int gain_db);
    esp_err_t rtl_init_baseband();
    esp_err_t rtl_reset_buffer();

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

    uint8_t r82xx_shadow_[32] = {};
    uint8_t r82xx_i2c_addr_ = 0x34;
    uint64_t center_freq_hz_ = 100100000ULL;
    uint32_t sample_rate_hz_ = 1024000;
    int gain_db_ = 28;
    RadioDataCallback cb_;
    char status_[96] = "RTL-SDR OFF";
};
