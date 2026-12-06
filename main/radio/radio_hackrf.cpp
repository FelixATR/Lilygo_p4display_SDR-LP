#include "radio/radio_hackrf.h"
#include "esp_log.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace {
constexpr const char* TAG = "radio_hackrf";

// HackRF One USB VID/PID & Vendor Request IDs
constexpr uint16_t kHackRfVid = 0x1D50;
constexpr uint16_t kHackRfPid = 0x6089;

constexpr uint8_t kReqSetTransceiverMode = 1;
constexpr uint8_t kReqSampleRateSet      = 6;
constexpr uint8_t kReqBasebandFilterBw   = 7;
constexpr uint8_t kReqAmpEnable          = 14;
constexpr uint8_t kReqSetFreq            = 16;
constexpr uint8_t kReqSetLnaGain         = 19;
constexpr uint8_t kReqSetVgaGain         = 20;
constexpr uint8_t kReqAntennaEnable      = 23;

constexpr uint16_t kModeOff = 0;
constexpr uint16_t kModeRx  = 1;

constexpr size_t kBulkBufBytes = 16384;
}  // namespace

void RadioHackRf::usb_daemon_task(void* arg) {
    auto* self = static_cast<RadioHackRf*>(arg);
    while (self->usb_running_.load()) {
        uint32_t flags = 0;
        usb_host_lib_handle_events(pdMS_TO_TICKS(50), &flags);
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            usb_host_device_free_all();
        }
    }
    self->daemon_task_ = nullptr;
    vTaskDelete(nullptr);
}

void RadioHackRf::client_event_cb(const usb_host_client_event_msg_t* msg, void* arg) {
    auto* self = static_cast<RadioHackRf*>(arg);
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        self->dev_addr_ = msg->new_dev.address;
        self->dev_found_.store(true);
        if (self->dev_ready_sem_) xSemaphoreGive(self->dev_ready_sem_);
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        self->streaming_.store(false);
        self->dev_found_.store(false);
        snprintf(self->status_, sizeof(self->status_), "HackRF disconnected");
    }
}

void RadioHackRf::usb_client_task(void* arg) {
    auto* self = static_cast<RadioHackRf*>(arg);
    while (self->usb_running_.load()) {
        if (self->client_hdl_) {
            usb_host_client_handle_events(self->client_hdl_, pdMS_TO_TICKS(40));
        } else {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
    self->client_task_ = nullptr;
    vTaskDelete(nullptr);
}

void RadioHackRf::ctrl_xfer_cb(usb_transfer_t* xfer) {
    auto* self = static_cast<RadioHackRf*>(xfer->context);
    self->last_ctrl_status_ = (xfer->status == USB_TRANSFER_STATUS_COMPLETED) ? ESP_OK : ESP_FAIL;
    if (self->ctrl_done_sem_) xSemaphoreGive(self->ctrl_done_sem_);
}

void RadioHackRf::bulk_xfer_cb(usb_transfer_t* xfer) {
    auto* self = static_cast<RadioHackRf*>(xfer->context);
    if (!self->streaming_.load()) return;

    if (xfer->status == USB_TRANSFER_STATUS_COMPLETED && xfer->actual_num_bytes >= 2 && self->cb_) {
        RadioDataPacket pkt;
        pkt.format = SampleFormat::kIqS8;
        pkt.center_freq_hz = self->center_freq_hz_;
        pkt.sample_rate_hz = self->sample_rate_hz_;
        pkt.span_hz = self->sample_rate_hz_;
        pkt.data = xfer->data_buffer;
        pkt.count = xfer->actual_num_bytes / 2;
        self->cb_(pkt);
    }

    if (self->streaming_.load() && self->dev_hdl_) {
        usb_host_transfer_submit(xfer);
    }
}

esp_err_t RadioHackRf::vendor_req(uint8_t bm_req_type, uint8_t req, uint16_t val, uint16_t idx,
                                  uint8_t* data, uint16_t len) {
    if (!dev_hdl_ || !ctrl_xfer_) return ESP_ERR_INVALID_STATE;
    auto* setup = reinterpret_cast<usb_setup_packet_t*>(ctrl_xfer_->data_buffer);
    setup->bmRequestType = bm_req_type;
    setup->bRequest = req;
    setup->wValue = val;
    setup->wIndex = idx;
    setup->wLength = len;

    bool is_in = (bm_req_type & USB_BM_REQUEST_TYPE_DIR_IN) != 0;
    if (!is_in && data && len > 0) {
        std::memcpy(ctrl_xfer_->data_buffer + sizeof(usb_setup_packet_t), data, len);
    }

    ctrl_xfer_->device_handle = dev_hdl_;
    ctrl_xfer_->bEndpointAddress = 0;
    ctrl_xfer_->num_bytes = sizeof(usb_setup_packet_t) + len;
    ctrl_xfer_->callback = ctrl_xfer_cb;
    ctrl_xfer_->context = this;
    ctrl_xfer_->timeout_ms = 300;

    xSemaphoreTake(ctrl_done_sem_, 0);
    esp_err_t err = usb_host_transfer_submit_control(client_hdl_, ctrl_xfer_);
    if (err != ESP_OK) return err;
    if (xSemaphoreTake(ctrl_done_sem_, pdMS_TO_TICKS(400)) != pdTRUE) return ESP_ERR_TIMEOUT;

    if (last_ctrl_status_ == ESP_OK && is_in && data && len > 0) {
        std::memcpy(data, ctrl_xfer_->data_buffer + sizeof(usb_setup_packet_t), len);
    }
    return last_ctrl_status_;
}

esp_err_t RadioHackRf::power_on() {
    if (powered_) return ESP_OK;

    dev_ready_sem_ = xSemaphoreCreateBinary();
    ctrl_done_sem_ = xSemaphoreCreateBinary();
    dev_found_.store(false);

    usb_host_config_t host_cfg = {};
    host_cfg.skip_phy_setup = false;
    host_cfg.intr_flags = ESP_INTR_FLAG_LEVEL1;
    esp_err_t err = usb_host_install(&host_cfg);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        snprintf(status_, sizeof(status_), "USB Host install failed");
        return err;
    }
    usb_installed_ = true;
    usb_running_.store(true);

    xTaskCreatePinnedToCore(usb_daemon_task, "hrf_usb_d", 6144, this, 5, &daemon_task_, 1);

    usb_host_client_config_t cli_cfg = {};
    cli_cfg.is_synchronous = false;
    cli_cfg.max_num_event_msg = 8;
    cli_cfg.async.client_event_callback = client_event_cb;
    cli_cfg.async.callback_arg = this;
    err = usb_host_client_register(&cli_cfg, &client_hdl_);
    if (err != ESP_OK) {
        power_off();
        snprintf(status_, sizeof(status_), "USB client register failed");
        return err;
    }

    xTaskCreatePinnedToCore(usb_client_task, "hrf_usb_c", 8192, this, 5, &client_task_, 1);

    if (xSemaphoreTake(dev_ready_sem_, pdMS_TO_TICKS(2500)) != pdTRUE || !dev_found_.load()) {
        power_off();
        snprintf(status_, sizeof(status_), "No HackRF found (V1.0 needs 5V on P4 USB-C)");
        ESP_LOGW(TAG, "%s", status_);
        return ESP_ERR_NOT_FOUND;
    }

    err = usb_host_device_open(client_hdl_, dev_addr_, &dev_hdl_);
    if (err != ESP_OK) {
        power_off();
        snprintf(status_, sizeof(status_), "USB device open failed");
        return err;
    }

    const usb_device_desc_t* desc = nullptr;
    usb_host_get_device_descriptor(dev_hdl_, &desc);
    if (!desc || desc->idVendor != kHackRfVid || desc->idProduct != kHackRfPid) {
        snprintf(status_, sizeof(status_), "USB dev %04X:%04X is not HackRF",
                 desc ? desc->idVendor : 0, desc ? desc->idProduct : 0);
        power_off();
        return ESP_ERR_NOT_SUPPORTED;
    }

    usb_host_interface_claim(client_hdl_, dev_hdl_, 0, 0);
    usb_host_transfer_alloc(64, 0, &ctrl_xfer_);

    // Force RF Amp OFF & Antenna Bias-T OFF for minimum USB power draw!
    vendor_req(0x40, kReqAmpEnable, 0, 0, nullptr, 0);
    vendor_req(0x40, kReqAntennaEnable, 0, 0, nullptr, 0);

    powered_ = true;
    set_sample_rate(sample_rate_hz_);
    set_frequency(center_freq_hz_);
    set_gain_db(gain_db_);

    snprintf(status_, sizeof(status_), "HackRF One RX (Amp/Bias OFF, %lu Msps)",
             static_cast<unsigned long>(sample_rate_hz_ / 1000000));
    ESP_LOGI(TAG, "%s", status_);
    return ESP_OK;
}

esp_err_t RadioHackRf::power_off() {
    stop_rx();

    if (dev_hdl_ && ctrl_xfer_) {
        vendor_req(0x40, kReqSetTransceiverMode, kModeOff, 0, nullptr, 0);
    }
    if (ctrl_xfer_) {
        usb_host_transfer_free(ctrl_xfer_);
        ctrl_xfer_ = nullptr;
    }
    if (dev_hdl_ && client_hdl_) {
        usb_host_interface_release(client_hdl_, dev_hdl_, 0);
        usb_host_device_close(client_hdl_, dev_hdl_);
        dev_hdl_ = nullptr;
    }

    usb_running_.store(false);
    if (client_hdl_) {
        usb_host_client_unblock(client_hdl_);
    }
    for (int i = 0; i < 40 && client_task_; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (client_hdl_) {
        usb_host_client_deregister(client_hdl_);
        client_hdl_ = nullptr;
    }
    for (int i = 0; i < 40 && daemon_task_; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (usb_installed_) {
        usb_host_device_free_all();
        if (usb_host_uninstall() == ESP_OK) {
            usb_installed_ = false;
        }
    }
    if (dev_ready_sem_) { vSemaphoreDelete(dev_ready_sem_); dev_ready_sem_ = nullptr; }
    if (ctrl_done_sem_) { vSemaphoreDelete(ctrl_done_sem_); ctrl_done_sem_ = nullptr; }

    powered_ = false;
    return ESP_OK;
}

esp_err_t RadioHackRf::set_frequency(uint64_t freq_hz) {
    center_freq_hz_ = freq_hz;
    if (!powered_) return ESP_OK;
    struct {
        uint32_t freq_mhz;
        uint32_t freq_hz;
    } params;
    params.freq_mhz = static_cast<uint32_t>(freq_hz / 1000000ULL);
    params.freq_hz  = static_cast<uint32_t>(freq_hz % 1000000ULL);
    return vendor_req(0x40, kReqSetFreq, 0, 0, reinterpret_cast<uint8_t*>(&params), sizeof(params));
}

esp_err_t RadioHackRf::set_sample_rate(uint32_t rate_hz) {
    // Cap at 4 Msps in low-power firmware to protect ESP32-P4 USB/power budget
    rate_hz = std::clamp<uint32_t>(rate_hz, 2000000, 4000000);
    sample_rate_hz_ = rate_hz;
    if (!powered_) return ESP_OK;
    struct {
        uint32_t freq_hz;
        uint32_t divider;
    } params = {rate_hz, 1};
    vendor_req(0x40, kReqSampleRateSet, 0, 0, reinterpret_cast<uint8_t*>(&params), sizeof(params));
    // Set baseband filter bandwidth to 1.75 MHz
    uint32_t bw = 1750000;
    return vendor_req(0x40, kReqBasebandFilterBw, static_cast<uint16_t>(bw & 0xFFFF),
                      static_cast<uint16_t>(bw >> 16), nullptr, 0);
}

esp_err_t RadioHackRf::set_gain_db(int gain_db) {
    gain_db_ = std::clamp(gain_db, 0, 62);
    if (!powered_) return ESP_OK;
    uint16_t lna = static_cast<uint16_t>(std::min(40, (gain_db_ / 8) * 8));
    uint16_t vga = static_cast<uint16_t>(std::min(62, (gain_db_ / 2) * 2));
    uint8_t retval = 0;
    vendor_req(0xC0, kReqSetLnaGain, 0, lna, &retval, 1);
    return vendor_req(0xC0, kReqSetVgaGain, 0, vga, &retval, 1);
}

esp_err_t RadioHackRf::start_rx(RadioDataCallback cb) {
    if (!powered_ || !dev_hdl_) return ESP_ERR_INVALID_STATE;
    stop_rx();
    cb_ = std::move(cb);
    vendor_req(0x40, kReqSetTransceiverMode, kModeRx, 0, nullptr, 0);
    streaming_.store(true);

    for (int i = 0; i < 4; ++i) {
        if (usb_host_transfer_alloc(kBulkBufBytes, 0, &bulk_xfers_[i]) == ESP_OK) {
            bulk_xfers_[i]->device_handle = dev_hdl_;
            bulk_xfers_[i]->bEndpointAddress = 0x81;
            bulk_xfers_[i]->num_bytes = kBulkBufBytes;
            bulk_xfers_[i]->callback = bulk_xfer_cb;
            bulk_xfers_[i]->context = this;
            usb_host_transfer_submit(bulk_xfers_[i]);
        }
    }
    return ESP_OK;
}

esp_err_t RadioHackRf::stop_rx() {
    streaming_.store(false);
    vTaskDelay(pdMS_TO_TICKS(30));
    for (int i = 0; i < 4; ++i) {
        if (bulk_xfers_[i]) {
            usb_host_transfer_free(bulk_xfers_[i]);
            bulk_xfers_[i] = nullptr;
        }
    }
    return ESP_OK;
}
