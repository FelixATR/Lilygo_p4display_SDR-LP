#include "radio/radio_rtlsdr.h"
#include "esp_log.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace {
constexpr const char* TAG = "radio_rtlsdr";

// RTL2832U USB Blocks
constexpr uint8_t kBlockDemod = 0;
constexpr uint8_t kBlockUsb   = 1;
constexpr uint8_t kBlockSys   = 2;
constexpr uint8_t kBlockIic   = 6;

// Common RTL2832U USB VID/PIDs (Generic, RTL-SDR Blog V3/V4, Nooelec)
bool is_rtlsdr_vid_pid(uint16_t vid, uint16_t pid) {
    if (vid == 0x0BDA && (pid == 0x2832 || pid == 0x2838)) return true;
    if (vid == 0x1F4D && (pid == 0xA803 || pid == 0xB803 || pid == 0xC803)) return true;
    return false;
}

// Initial R820T2 registers (0x05 .. 0x1F)
constexpr uint8_t kR82xxInitRegs[] = {
    0x83, 0x32, 0x75, 0xC0, 0x40, 0xD6, 0x6C, 0xF5,
    0x63, 0x75, 0x68, 0x6C, 0x83, 0x80, 0x00, 0x0F,
    0x00, 0xC0, 0x30, 0x48, 0xCC, 0x60, 0x00, 0x54,
    0xAE, 0x4A, 0xC0
};

constexpr size_t kBulkBufBytes = 16384;  // 8192 complex IQ samples per transfer
}  // namespace

void RadioRtlSdr::usb_daemon_task(void* arg) {
    auto* self = static_cast<RadioRtlSdr*>(arg);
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

void RadioRtlSdr::client_event_cb(const usb_host_client_event_msg_t* msg, void* arg) {
    auto* self = static_cast<RadioRtlSdr*>(arg);
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        self->dev_addr_ = msg->new_dev.address;
        self->dev_found_.store(true);
        if (self->dev_ready_sem_) xSemaphoreGive(self->dev_ready_sem_);
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        self->streaming_.store(false);
        self->dev_found_.store(false);
        snprintf(self->status_, sizeof(self->status_), "RTL-SDR disconnected");
    }
}

void RadioRtlSdr::usb_client_task(void* arg) {
    auto* self = static_cast<RadioRtlSdr*>(arg);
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

void RadioRtlSdr::ctrl_xfer_cb(usb_transfer_t* xfer) {
    auto* self = static_cast<RadioRtlSdr*>(xfer->context);
    self->last_ctrl_status_ = (xfer->status == USB_TRANSFER_STATUS_COMPLETED) ? ESP_OK : ESP_FAIL;
    if (self->ctrl_done_sem_) xSemaphoreGive(self->ctrl_done_sem_);
}

void RadioRtlSdr::bulk_xfer_cb(usb_transfer_t* xfer) {
    auto* self = static_cast<RadioRtlSdr*>(xfer->context);
    if (!self->streaming_.load()) return;

    if (xfer->status == USB_TRANSFER_STATUS_COMPLETED && xfer->actual_num_bytes >= 2 && self->cb_) {
        RadioDataPacket pkt;
        pkt.format = SampleFormat::kIqU8;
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

esp_err_t RadioRtlSdr::ctrl_transfer(uint8_t bm_req_type, uint8_t req, uint16_t val, uint16_t idx,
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

esp_err_t RadioRtlSdr::rtl_write_reg(uint8_t block, uint16_t addr, uint16_t val, uint8_t len) {
    uint8_t data[2];
    if (len == 1) {
        data[0] = static_cast<uint8_t>(val & 0xFF);
    } else {
        data[0] = static_cast<uint8_t>((val >> 8) & 0xFF);
        data[1] = static_cast<uint8_t>(val & 0xFF);
    }
    uint16_t idx = (static_cast<uint16_t>(block) << 8) | 0x10;
    return ctrl_transfer(0x40, 0, addr, idx, data, len);
}

esp_err_t RadioRtlSdr::rtl_read_reg(uint8_t block, uint16_t addr, uint8_t* dst, uint8_t len) {
    uint16_t idx = static_cast<uint16_t>(block) << 8;
    return ctrl_transfer(0xC0, 0, addr, idx, dst, len);
}

esp_err_t RadioRtlSdr::rtl_demod_write(uint8_t page, uint16_t addr, uint16_t val, uint8_t len) {
    uint8_t data[2];
    if (len == 1) {
        data[0] = static_cast<uint8_t>(val & 0xFF);
    } else {
        data[0] = static_cast<uint8_t>((val >> 8) & 0xFF);
        data[1] = static_cast<uint8_t>(val & 0xFF);
    }
    uint16_t idx = 0x10 | page;
    uint16_t shifted = static_cast<uint16_t>((addr << 8) | 0x20);
    esp_err_t err = ctrl_transfer(0x40, 0, shifted, idx, data, len);
    uint8_t dummy = 0;
    ctrl_transfer(0xC0, 0, 0x0120, 0x0A, &dummy, 1);  // Demod read flush
    return err;
}

esp_err_t RadioRtlSdr::rtl_i2c_repeater(bool on) {
    return rtl_demod_write(1, 0x01, on ? 0x18 : 0x10, 1);
}

esp_err_t RadioRtlSdr::r82xx_write(uint8_t reg, const uint8_t* vals, uint8_t len) {
    uint8_t buf[32];
    if (len + 1 > sizeof(buf)) return ESP_ERR_INVALID_SIZE;
    buf[0] = reg;
    std::memcpy(buf + 1, vals, len);
    if (reg >= 0x05 && (reg - 0x05 + len) <= sizeof(r82xx_shadow_)) {
        std::memcpy(&r82xx_shadow_[reg - 0x05], vals, len);
    }
    return ctrl_transfer(0x40, 0, r82xx_i2c_addr_, (kBlockIic << 8) | 0x10, buf, len + 1);
}

esp_err_t RadioRtlSdr::rtl_init_baseband() {
    // Initialize USB & SYS blocks, explicitly keep GPIO0 (Bias-T) OFF to save power!
    rtl_write_reg(kBlockUsb, 0x2000, 0x09, 1);  // USB_SYSCTL
    rtl_write_reg(kBlockUsb, 0x2148, 0x00, 1);  // EPA_MAXPKT
    rtl_write_reg(kBlockUsb, 0x2158, 0x02, 1);
    rtl_write_reg(kBlockSys, 0x3000, 0x00, 1);  // DEMOD_CTL_1
    rtl_write_reg(kBlockSys, 0x300B, 0xE8, 1);  // Enable ADC & demod
    rtl_write_reg(kBlockSys, 0x3004, 0x00, 1);  // GPO = 0 (Bias-T OFF!)
    rtl_write_reg(kBlockSys, 0x3003, 0x01, 1);  // GPOE
    rtl_write_reg(kBlockSys, 0x300B, 0xE8, 1);

    // Reset demod & set IF mode for R820T2 (3.57 MHz IF)
    rtl_demod_write(1, 0x01, 0x14, 1);
    rtl_demod_write(1, 0x01, 0x10, 1);
    rtl_demod_write(1, 0x15, 0x00, 1);
    rtl_demod_write(1, 0x16, 0x0000, 2);
    rtl_demod_write(1, 0x00, 0x00, 1);
    rtl_demod_write(0, 0x19, 0x05, 1);
    rtl_demod_write(1, 0x93, 0xF0, 1);
    rtl_demod_write(1, 0x94, 0x0F, 1);
    rtl_demod_write(1, 0x11, 0x00, 1);
    rtl_demod_write(1, 0x04, 0x00, 1);
    rtl_demod_write(0, 0x61, 0x60, 1);
    rtl_demod_write(0, 0x06, 0x80, 1);  // ADC_I mode
    rtl_demod_write(1, 0xB1, 0x1B, 1);
    rtl_demod_write(0, 0x0D, 0x83, 1);

    // Set RTL2832U IF frequency to 3.57 MHz for R820T2/R828D
    // if_freq = -3570000 * 2^22 / 28800000
    int32_t if_freq = -519893;
    rtl_demod_write(1, 0x19, (if_freq >> 16) & 0x3F, 1);
    rtl_demod_write(1, 0x1A, (if_freq >> 8) & 0xFF, 1);
    rtl_demod_write(1, 0x1B, if_freq & 0xFF, 1);
    return ESP_OK;
}

esp_err_t RadioRtlSdr::r82xx_init() {
    rtl_i2c_repeater(true);
    // Probe R820T2 (0x34) or R828D (0x74)
    uint8_t probe = 0;
    r82xx_i2c_addr_ = 0x34;
    if (ctrl_transfer(0xC0, 0, r82xx_i2c_addr_, kBlockIic << 8, &probe, 1) != ESP_OK) {
        r82xx_i2c_addr_ = 0x74;
    }
    std::memcpy(r82xx_shadow_, kR82xxInitRegs, sizeof(kR82xxInitRegs));
    esp_err_t err = r82xx_write(0x05, kR82xxInitRegs, sizeof(kR82xxInitRegs));
    rtl_i2c_repeater(false);
    return err;
}

esp_err_t RadioRtlSdr::r82xx_set_freq(uint32_t freq_hz) {
    // R820T2 fractional-N PLL calculation (XTAL = 28.8 MHz, IF = 3.57 MHz)
    uint64_t lo_freq = static_cast<uint64_t>(freq_hz) + 3570000ULL;
    uint8_t mix_div = 2;
    uint8_t div_num = 0;
    while (mix_div <= 64) {
        if ((lo_freq * mix_div) >= 1770000000ULL && (lo_freq * mix_div) < 3540000000ULL) {
            break;
        }
        mix_div <<= 1;
        div_num++;
    }
    uint64_t vco_freq = lo_freq * mix_div;
    uint32_t pll_ref = 28800000U;
    uint32_t nint = static_cast<uint32_t>(vco_freq / (2ULL * pll_ref));
    uint32_t vco_fra = static_cast<uint32_t>(vco_freq - 2ULL * pll_ref * nint);
    uint32_t sdm = static_cast<uint32_t>((static_cast<uint64_t>(vco_fra) << 16) / (2ULL * pll_ref));

    uint8_t ni = static_cast<uint8_t>((nint - 13) / 4);
    uint8_t si = static_cast<uint8_t>(nint - 4 * ni - 13);

    rtl_i2c_repeater(true);
    uint8_t reg10 = static_cast<uint8_t>((div_num << 5) | (r82xx_shadow_[0x10 - 0x05] & 0x1F));
    uint8_t reg14 = static_cast<uint8_t>((ni & 0x3F) | ((si & 0x03) << 6));
    uint8_t reg12 = static_cast<uint8_t>(sdm == 0 ? 0x08 : 0x00);
    uint8_t reg15 = static_cast<uint8_t>((sdm >> 8) & 0xFF);
    uint8_t reg16 = static_cast<uint8_t>(sdm & 0xFF);

    r82xx_write(0x10, &reg10, 1);
    r82xx_write(0x12, &reg12, 1);
    r82xx_write(0x14, &reg14, 1);
    r82xx_write(0x15, &reg15, 1);
    r82xx_write(0x16, &reg16, 1);
    rtl_i2c_repeater(false);
    return ESP_OK;
}

esp_err_t RadioRtlSdr::r82xx_set_gain(int gain_db) {
    gain_db = std::clamp(gain_db, 0, 49);
    uint8_t lna_idx = static_cast<uint8_t>(std::min(15, gain_db / 3));
    uint8_t mix_idx = static_cast<uint8_t>(std::min(15, gain_db / 4));
    uint8_t r05 = static_cast<uint8_t>(0x10 | (lna_idx & 0x0F));  // Manual LNA
    uint8_t r07 = static_cast<uint8_t>(0x10 | (mix_idx & 0x0F));  // Manual Mixer
    rtl_i2c_repeater(true);
    r82xx_write(0x05, &r05, 1);
    r82xx_write(0x07, &r07, 1);
    rtl_i2c_repeater(false);
    return ESP_OK;
}

esp_err_t RadioRtlSdr::rtl_reset_buffer() {
    rtl_write_reg(kBlockUsb, 0x2140, 0x09, 1);
    rtl_write_reg(kBlockUsb, 0x2140, 0x00, 1);
    return ESP_OK;
}

esp_err_t RadioRtlSdr::power_on() {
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

    xTaskCreatePinnedToCore(usb_daemon_task, "rtl_usb_d", 6144, this, 5, &daemon_task_, 1);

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

    xTaskCreatePinnedToCore(usb_client_task, "rtl_usb_c", 8192, this, 5, &client_task_, 1);

    // Wait up to 2.5 s for RTL-SDR enumeration (handles V1.0 missing VBUS cleanly!)
    if (xSemaphoreTake(dev_ready_sem_, pdMS_TO_TICKS(2500)) != pdTRUE || !dev_found_.load()) {
        power_off();
        snprintf(status_, sizeof(status_), "No RTL-SDR found (V1.0 needs 5V on P4 USB-C)");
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
    if (!desc || !is_rtlsdr_vid_pid(desc->idVendor, desc->idProduct)) {
        snprintf(status_, sizeof(status_), "USB dev %04X:%04X is not RTL-SDR",
                 desc ? desc->idVendor : 0, desc ? desc->idProduct : 0);
        power_off();
        return ESP_ERR_NOT_SUPPORTED;
    }

    usb_host_interface_claim(client_hdl_, dev_hdl_, 0, 0);
    usb_host_transfer_alloc(64, 0, &ctrl_xfer_);

    rtl_init_baseband();
    r82xx_init();
    set_sample_rate(sample_rate_hz_);
    set_frequency(center_freq_hz_);
    set_gain_db(gain_db_);

    powered_ = true;
    snprintf(status_, sizeof(status_), "RTL-SDR %04X:%04X (Bias-T OFF, %lu ksps)",
             desc->idVendor, desc->idProduct, static_cast<unsigned long>(sample_rate_hz_ / 1000));
    ESP_LOGI(TAG, "%s", status_);
    return ESP_OK;
}

esp_err_t RadioRtlSdr::power_off() {
    stop_rx();

    if (ctrl_xfer_) {
        usb_host_transfer_free(ctrl_xfer_);
        ctrl_xfer_ = nullptr;
    }
    if (dev_hdl_ && client_hdl_) {
        usb_host_interface_release(client_hdl_, dev_hdl_, 0);
        usb_host_device_close(client_hdl_, dev_hdl_);
        dev_hdl_ = nullptr;
    }

    // Order matters for ESP-IDF USB Host teardown:
    // 1) Stop client task & deregister client while daemon is still running so
    //    daemon receives USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS and frees devices.
    // 2) Then stop daemon task and call usb_host_uninstall().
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

esp_err_t RadioRtlSdr::set_frequency(uint64_t freq_hz) {
    center_freq_hz_ = freq_hz;
    if (!powered_) return ESP_OK;
    return r82xx_set_freq(static_cast<uint32_t>(freq_hz));
}

esp_err_t RadioRtlSdr::set_sample_rate(uint32_t rate_hz) {
    rate_hz = std::clamp<uint32_t>(rate_hz, 225001, 2400000);
    sample_rate_hz_ = rate_hz;
    if (!powered_) return ESP_OK;

    // Resampling ratio: (28.8e6 * 2^22) / rate_hz
    uint32_t rsamp = static_cast<uint32_t>((28800000ULL << 22) / rate_hz);
    rsamp &= ~3U;
    rtl_demod_write(1, 0x9F, static_cast<uint16_t>(rsamp >> 16), 2);
    rtl_demod_write(1, 0xA1, static_cast<uint16_t>(rsamp & 0xFFFF), 2);
    rtl_demod_write(1, 0x01, 0x14, 1);
    rtl_demod_write(1, 0x01, 0x10, 1);
    return ESP_OK;
}

esp_err_t RadioRtlSdr::set_gain_db(int gain_db) {
    gain_db_ = gain_db;
    if (!powered_) return ESP_OK;
    return r82xx_set_gain(gain_db);
}

esp_err_t RadioRtlSdr::start_rx(RadioDataCallback cb) {
    if (!powered_ || !dev_hdl_) return ESP_ERR_INVALID_STATE;
    stop_rx();
    cb_ = std::move(cb);
    rtl_reset_buffer();
    streaming_.store(true);

    for (int i = 0; i < 4; ++i) {
        if (usb_host_transfer_alloc(kBulkBufBytes, 0, &bulk_xfers_[i]) == ESP_OK) {
            bulk_xfers_[i]->device_handle = dev_hdl_;
            bulk_xfers_[i]->bEndpointAddress = 0x81;  // EP1 IN Bulk
            bulk_xfers_[i]->num_bytes = kBulkBufBytes;
            bulk_xfers_[i]->callback = bulk_xfer_cb;
            bulk_xfers_[i]->context = this;
            usb_host_transfer_submit(bulk_xfers_[i]);
        }
    }
    return ESP_OK;
}

esp_err_t RadioRtlSdr::stop_rx() {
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
