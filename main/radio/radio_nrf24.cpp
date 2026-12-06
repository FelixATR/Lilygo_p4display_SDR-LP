#include "radio/radio_nrf24.h"
#include "board/p4_pins.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <cstdio>

namespace {
constexpr const char* TAG = "radio_nrf24";
constexpr uint8_t kRegConfig  = 0x00;
constexpr uint8_t kRegEnAa    = 0x01;
constexpr uint8_t kRegRfCh    = 0x05;
constexpr uint8_t kRegRfSetup = 0x06;
constexpr uint8_t kRegRpd     = 0x09;
}  // namespace

void RadioNrf24::attach(spi_host_device_t host, PowerGovernor* power_gov) {
    spi_host_ = host;
    power_gov_ = power_gov;

    gpio_config_t gc = {};
    gc.pin_bit_mask = (1ULL << p4_pins::kNrf24Ce);
    gc.mode = GPIO_MODE_OUTPUT;
    gpio_config(&gc);
    gpio_set_level(static_cast<gpio_num_t>(p4_pins::kNrf24Ce), 0);
}

esp_err_t RadioNrf24::write_reg(uint8_t reg, uint8_t val) {
    if (!spi_dev_) return ESP_ERR_INVALID_STATE;
    spi_transaction_t t = {};
    t.length = 16;
    t.tx_data[0] = 0x20 | (reg & 0x1F);
    t.tx_data[1] = val;
    t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    return spi_device_polling_transmit(spi_dev_, &t);
}

esp_err_t RadioNrf24::read_reg(uint8_t reg, uint8_t* val) {
    if (!spi_dev_ || !val) return ESP_ERR_INVALID_ARG;
    spi_transaction_t t = {};
    t.length = 16;
    t.tx_data[0] = reg & 0x1F;
    t.tx_data[1] = 0xFF;
    t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    esp_err_t err = spi_device_polling_transmit(spi_dev_, &t);
    if (err == ESP_OK) *val = t.rx_data[1];
    return err;
}

esp_err_t RadioNrf24::power_on() {
    if (powered_) return ESP_OK;
    if (!power_gov_ || !power_gov_->kbd_expander()) {
        snprintf(status_, sizeof(status_), "Keyboard T-MixRF not detected");
        return ESP_ERR_NOT_FOUND;
    }

    power_gov_->set_kbd_rf_power(true);

    if (!spi_dev_) {
        spi_device_interface_config_t dev_cfg = {};
        dev_cfg.clock_speed_hz = 4000000;
        dev_cfg.mode = 0;
        dev_cfg.spics_io_num = p4_pins::kNrf24Cs;
        dev_cfg.queue_size = 2;
        esp_err_t err = spi_bus_add_device(spi_host_, &dev_cfg, &spi_dev_);
        if (err != ESP_OK) {
            power_gov_->set_kbd_rf_power(false);
            return err;
        }
    }

    // Power UP in PRX mode, disable Auto-Ack, 1 Mbps (sharp 1 MHz channels)
    write_reg(kRegEnAa, 0x00);
    write_reg(kRegRfSetup, 0x07);
    write_reg(kRegConfig, 0x03);  // PWR_UP=1, PRIM_RX=1
    vTaskDelay(pdMS_TO_TICKS(5));

    uint8_t cfg_rb = 0;
    read_reg(kRegConfig, &cfg_rb);
    if (cfg_rb != 0x03) {
        snprintf(status_, sizeof(status_), "nRF24 not responding (cfg=0x%02X)", cfg_rb);
        power_gov_->set_kbd_rf_power(false);
        return ESP_ERR_NOT_FOUND;
    }

    powered_ = true;
    snprintf(status_, sizeof(status_), "nRF24 2.4G 126-ch scanner (~14 mA)");
    ESP_LOGI(TAG, "%s", status_);
    return ESP_OK;
}

esp_err_t RadioNrf24::power_off() {
    stop_rx();
    gpio_set_level(static_cast<gpio_num_t>(p4_pins::kNrf24Ce), 0);
    if (powered_ && spi_dev_) {
        write_reg(kRegConfig, 0x00);  // PWR_DOWN
    }
    if (power_gov_) {
        power_gov_->set_kbd_rf_power(false);
    }
    powered_ = false;
    snprintf(status_, sizeof(status_), "nRF24 OFF");
    return ESP_OK;
}

esp_err_t RadioNrf24::set_frequency(uint64_t freq_hz) { (void)freq_hz; return ESP_OK; }
esp_err_t RadioNrf24::set_sample_rate(uint32_t rate_hz) { (void)rate_hz; return ESP_OK; }
esp_err_t RadioNrf24::set_gain_db(int gain_db) { (void)gain_db; return ESP_OK; }

esp_err_t RadioNrf24::start_rx(RadioDataCallback cb) {
    if (!powered_) return ESP_ERR_INVALID_STATE;
    stop_rx();
    cb_ = std::move(cb);
    streaming_.store(true);
    xTaskCreatePinnedToCore(rx_task_trampoline, "nrf24_rx", 4096, this, 4, &rx_task_, 1);
    return ESP_OK;
}

esp_err_t RadioNrf24::stop_rx() {
    streaming_.store(false);
    if (rx_task_) {
        for (int i = 0; i < 40 && rx_task_ != nullptr; ++i) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    return ESP_OK;
}

void RadioNrf24::rx_task_trampoline(void* arg) {
    static_cast<RadioNrf24*>(arg)->rx_task_loop();
}

void RadioNrf24::rx_task_loop() {
    constexpr int kChans = 126;
    float bins[kChans];
    for (int i = 0; i < kChans; ++i) bins[i] = -105.0f;

    while (streaming_.load()) {
        for (int ch = 0; ch < kChans && streaming_.load(); ++ch) {
            write_reg(kRegRfCh, static_cast<uint8_t>(ch));
            gpio_set_level(static_cast<gpio_num_t>(p4_pins::kNrf24Ce), 1);
            esp_rom_delay_us(170);
            uint8_t rpd = 0;
            read_reg(kRegRpd, &rpd);
            gpio_set_level(static_cast<gpio_num_t>(p4_pins::kNrf24Ce), 0);

            // Smooth RPD duty-cycle into approximate dBm (-105 to -40 dBm)
            float target = (rpd & 0x01) ? -45.0f : -105.0f;
            bins[ch] = bins[ch] * 0.65f + target * 0.35f;
        }

        if (streaming_.load() && cb_) {
            RadioDataPacket pkt;
            pkt.format = SampleFormat::kSpectrumDbm;
            pkt.center_freq_hz = 2463000000ULL;
            pkt.sample_rate_hz = 126000000;
            pkt.span_hz = 126000000;
            pkt.data = bins;
            pkt.count = kChans;
            cb_(pkt);
        }

        vTaskDelay(pdMS_TO_TICKS(30));
    }

    gpio_set_level(static_cast<gpio_num_t>(p4_pins::kNrf24Ce), 0);
    rx_task_ = nullptr;
    vTaskDelete(nullptr);
}
