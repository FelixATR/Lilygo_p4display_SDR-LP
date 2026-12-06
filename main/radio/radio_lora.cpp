#include "radio/radio_lora.h"
#include "board/p4_pins.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <cstdio>
#include <cstring>

namespace {
constexpr const char* TAG = "radio_lora";

// SX1262 opcodes
constexpr uint8_t kOpSetSleep       = 0x84;
constexpr uint8_t kOpSetStandby     = 0x80;
constexpr uint8_t kOpSetRx          = 0x82;
constexpr uint8_t kOpSetPacketType  = 0x8A;
constexpr uint8_t kOpSetRfFreq      = 0x86;
constexpr uint8_t kOpGetRssiInst    = 0x15;
constexpr uint8_t kOpReadReg        = 0x1D;
constexpr uint8_t kOpSetRegulator   = 0x96;
constexpr uint8_t kOpSetDio2RfSw    = 0x9D;
constexpr uint8_t kOpSetDio3Tcxo    = 0x97;
constexpr uint8_t kOpCalibrate      = 0x89;
constexpr uint8_t kOpSetModParams   = 0x8B;
}  // namespace

void RadioLora::attach(spi_host_device_t host, Xl95x5* host_expander) {
    spi_host_ = host;
    expander_ = host_expander;

    gpio_config_t gc = {};
    gc.pin_bit_mask = (1ULL << p4_pins::kLoraBusy);
    gc.mode = GPIO_MODE_INPUT;
    gpio_config(&gc);
}

RadioCaps RadioLora::caps() const {
    if (chip_type_ == OnboardLoraChip::kLr2021) {
        return {"LR2021", "Onboard LR2021 Sub-GHz/2.4G", 150000000ULL, 2500000000ULL, false, false, 12};
    }
    return {"SX1262", "Onboard SX1262 LoRa/FSK", 150000000ULL, 960000000ULL, false, false, 10};
}

bool RadioLora::wait_busy(uint32_t timeout_ms) {
    uint32_t waited = 0;
    while (gpio_get_level(static_cast<gpio_num_t>(p4_pins::kLoraBusy)) != 0) {
        if (waited >= timeout_ms) return false;
        vTaskDelay(pdMS_TO_TICKS(1));
        waited++;
    }
    return true;
}

esp_err_t RadioLora::sx_cmd(uint8_t opcode, const uint8_t* tx, size_t tx_len, uint8_t* rx, size_t rx_len) {
    if (!spi_dev_) return ESP_ERR_INVALID_STATE;
    wait_busy(30);

    uint8_t tx_buf[32] = {};
    uint8_t rx_buf[32] = {};
    size_t total = 1 + tx_len + rx_len;
    if (total > sizeof(tx_buf)) return ESP_ERR_INVALID_SIZE;

    tx_buf[0] = opcode;
    if (tx && tx_len > 0) std::memcpy(tx_buf + 1, tx, tx_len);

    spi_transaction_t t = {};
    t.length = total * 8;
    t.tx_buffer = tx_buf;
    t.rx_buffer = rx_buf;
    esp_err_t err = spi_device_polling_transmit(spi_dev_, &t);
    if (err == ESP_OK && rx && rx_len > 0) {
        std::memcpy(rx, rx_buf + 1 + tx_len, rx_len);
    }
    return err;
}

esp_err_t RadioLora::sx_read_reg(uint16_t addr, uint8_t* dst, size_t len) {
    uint8_t hdr[3] = {static_cast<uint8_t>(addr >> 8), static_cast<uint8_t>(addr & 0xFF), 0x00};
    return sx_cmd(kOpReadReg, hdr, 3, dst, len);
}

esp_err_t RadioLora::sx_set_freq_hz(uint64_t freq_hz) {
    // RF_Freq = freq_hz * 2^25 / 32e6
    uint32_t reg = static_cast<uint32_t>((freq_hz << 25) / 32000000ULL);
    uint8_t p[4] = {
        static_cast<uint8_t>((reg >> 24) & 0xFF),
        static_cast<uint8_t>((reg >> 16) & 0xFF),
        static_cast<uint8_t>((reg >> 8) & 0xFF),
        static_cast<uint8_t>(reg & 0xFF),
    };
    return sx_cmd(kOpSetRfFreq, p, 4);
}

float RadioLora::sx_read_rssi_dbm() {
    uint8_t r[2] = {0, 0};
    if (sx_cmd(kOpGetRssiInst, nullptr, 0, r, 2) != ESP_OK) return -125.0f;
    return -static_cast<float>(r[1]) * 0.5f;
}

esp_err_t RadioLora::power_on() {
    if (powered_) return ESP_OK;

    if (!spi_dev_) {
        spi_device_interface_config_t dev_cfg = {};
        dev_cfg.clock_speed_hz = 8000000;
        dev_cfg.mode = 0;
        dev_cfg.spics_io_num = p4_pins::kLoraCs;
        dev_cfg.queue_size = 2;
        esp_err_t err = spi_bus_add_device(spi_host_, &dev_cfg, &spi_dev_);
        if (err != ESP_OK) {
            snprintf(status_, sizeof(status_), "SPI attach failed");
            return err;
        }
    }

    // Release reset via XL9535 IO16 and select onboard antenna path (SKY13453)
    if (expander_ && expander_->is_ready()) {
        expander_->write_pin(p4_pins::kXlSky13453Vctl, true);
        expander_->write_pin(p4_pins::kXlRadioRst, false);
        vTaskDelay(pdMS_TO_TICKS(10));
        expander_->write_pin(p4_pins::kXlRadioRst, true);
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    // Detect SX1262 via version string at 0x0320 ("SX1261" / "SX1262")
    uint8_t ver[8] = {};
    sx_read_reg(0x0320, ver, 6);
    if (std::memcmp(ver, "SX126", 5) == 0) {
        chip_type_ = OnboardLoraChip::kSx1262;
    } else {
        // Fallback probe for LR2021 GetVersion (0x0101)
        uint8_t lr_tx[4] = {0x01, 0x01, 0x00, 0x00};
        uint8_t lr_rx[4] = {};
        spi_transaction_t t = {};
        t.length = 32;
        t.tx_buffer = lr_tx;
        t.rx_buffer = lr_rx;
        spi_device_polling_transmit(spi_dev_, &t);
        if (lr_rx[2] == 0x01 || lr_rx[3] == 0x18) {
            chip_type_ = OnboardLoraChip::kLr2021;
        } else {
            chip_type_ = OnboardLoraChip::kSx1262;  // Assume SX1262 compatible
        }
    }

    if (chip_type_ == OnboardLoraChip::kSx1262) {
        uint8_t stby = 0x00;  // STDBY_RC
        sx_cmd(kOpSetStandby, &stby, 1);
        uint8_t reg_dcdc = 0x01;  // DC-DC regulator = HALF the RX current (~5 mA!)
        sx_cmd(kOpSetRegulator, &reg_dcdc, 1);
        uint8_t tcxo[4] = {0x02, 0x00, 0x01, 0x40};  // 1.8V TCXO, 5 ms
        sx_cmd(kOpSetDio3Tcxo, tcxo, 4);
        uint8_t dio2 = 0x01;  // DIO2 as RF switch
        sx_cmd(kOpSetDio2RfSw, &dio2, 1);
        uint8_t cal = 0x7F;
        sx_cmd(kOpCalibrate, &cal, 1);
        vTaskDelay(pdMS_TO_TICKS(10));
        // GFSK packet type for fast RSSI spectrum sweeping (~300 us per step!)
        uint8_t pkt_fsk = 0x00;
        sx_cmd(kOpSetPacketType, &pkt_fsk, 1);
        // Wide RX BW (117.3 kHz) for smooth spectrum sweeps
        uint8_t mod[8] = {0x00, 0x01, 0x00, 0x00, 0x0A, 0x00, 0x04, 0x00};
        sx_cmd(kOpSetModParams, mod, 8);
    }

    powered_ = true;
    snprintf(status_, sizeof(status_), "%s RX active (DC-DC low-power)",
             chip_type_ == OnboardLoraChip::kLr2021 ? "LR2021" : "SX1262");
    ESP_LOGI(TAG, "%s", status_);
    return ESP_OK;
}

esp_err_t RadioLora::power_off() {
    stop_rx();
    if (powered_ && spi_dev_ && chip_type_ == OnboardLoraChip::kSx1262) {
        uint8_t sleep_cfg = 0x00;  // Cold sleep (~160 nA!)
        sx_cmd(kOpSetSleep, &sleep_cfg, 1);
    }
    if (expander_ && expander_->is_ready()) {
        expander_->write_pin(p4_pins::kXlRadioRst, false);  // Hold in reset (zero draw)
    }
    powered_ = false;
    snprintf(status_, sizeof(status_), "LoRa OFF");
    return ESP_OK;
}

esp_err_t RadioLora::set_frequency(uint64_t freq_hz) {
    center_freq_hz_.store(freq_hz);
    return ESP_OK;
}

esp_err_t RadioLora::set_sample_rate(uint32_t rate_hz) {
    // Interpret rate_hz as sweep span (500 kHz .. 20 MHz) for RSSI sweeper
    uint32_t span = (rate_hz < 500000) ? 1000000 : (rate_hz > 20000000 ? 20000000 : rate_hz);
    span_hz_.store(span);
    return ESP_OK;
}

esp_err_t RadioLora::set_gain_db(int gain_db) {
    (void)gain_db;
    return ESP_OK;
}

esp_err_t RadioLora::start_rx(RadioDataCallback cb) {
    if (!powered_) return ESP_ERR_INVALID_STATE;
    stop_rx();
    cb_ = std::move(cb);
    streaming_.store(true);
    xTaskCreatePinnedToCore(rx_task_trampoline, "lora_rx", 4096, this, 4, &rx_task_, 1);
    return ESP_OK;
}

esp_err_t RadioLora::stop_rx() {
    streaming_.store(false);
    if (rx_task_) {
        for (int i = 0; i < 40 && rx_task_ != nullptr; ++i) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    return ESP_OK;
}

void RadioLora::rx_task_trampoline(void* arg) {
    static_cast<RadioLora*>(arg)->rx_task_loop();
}

void RadioLora::rx_task_loop() {
    constexpr int kBins = 128;
    float bins[kBins];
    uint8_t rx_cont[3] = {0xFF, 0xFF, 0xFF};

    while (streaming_.load()) {
        uint64_t fc = center_freq_hz_.load();
        uint32_t span = span_hz_.load();
        uint64_t f_start = (fc > span / 2) ? (fc - span / 2) : 150000000ULL;
        uint64_t step = span / kBins;
        if (step < 1000) step = 1000;

        for (int i = 0; i < kBins && streaming_.load(); ++i) {
            uint64_t f = f_start + static_cast<uint64_t>(i) * step;
            sx_set_freq_hz(f);
            sx_cmd(kOpSetRx, rx_cont, 3);
            esp_rom_delay_us(280);
            bins[i] = sx_read_rssi_dbm();
        }

        if (streaming_.load() && cb_) {
            RadioDataPacket pkt;
            pkt.format = SampleFormat::kSpectrumDbm;
            pkt.center_freq_hz = fc;
            pkt.sample_rate_hz = span;
            pkt.span_hz = span;
            pkt.data = bins;
            pkt.count = kBins;
            cb_(pkt);
        }

        // Low-power pacing (~10 sweeps/sec)
        vTaskDelay(pdMS_TO_TICKS(45));
    }

    uint8_t stby = 0x00;
    sx_cmd(kOpSetStandby, &stby, 1);
    rx_task_ = nullptr;
    vTaskDelete(nullptr);
}
