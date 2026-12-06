#include "radio/radio_cc1101.h"
#include "board/p4_pins.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <cstdio>

namespace {
constexpr const char* TAG = "radio_cc1101";

// CC1101 Command Strobes
constexpr uint8_t kStrobeSres  = 0x30;
constexpr uint8_t kStrobeSrx   = 0x34;
constexpr uint8_t kStrobeSidle = 0x36;
constexpr uint8_t kStrobeSpwd  = 0x39;

// Key CC1101 Registers
constexpr uint8_t kRegIocfg0   = 0x02;
constexpr uint8_t kRegPktctrl0 = 0x08;
constexpr uint8_t kRegFreq2    = 0x0D;
constexpr uint8_t kRegFreq1    = 0x0E;
constexpr uint8_t kRegFreq0    = 0x0F;
constexpr uint8_t kRegMdmcfg4  = 0x10;
constexpr uint8_t kRegMdmcfg3  = 0x11;
constexpr uint8_t kRegMdmcfg2  = 0x12;
constexpr uint8_t kRegMcsm0    = 0x18;
constexpr uint8_t kRegAgcctrl2 = 0x1B;
constexpr uint8_t kRegPartnum  = 0x30;
constexpr uint8_t kRegVersion  = 0x31;
constexpr uint8_t kRegRssi     = 0x34;
}  // namespace

void RadioCc1101::attach(spi_host_device_t host, PowerGovernor* power_gov) {
    spi_host_ = host;
    power_gov_ = power_gov;

    gpio_config_t gc = {};
    gc.pin_bit_mask = (1ULL << p4_pins::kCc1101Gdo0) | (1ULL << p4_pins::kCc1101Gdo2);
    gc.mode = GPIO_MODE_INPUT;
    gpio_config(&gc);
}

esp_err_t RadioCc1101::strobe(uint8_t cmd) {
    if (!spi_dev_) return ESP_ERR_INVALID_STATE;
    spi_transaction_t t = {};
    t.length = 8;
    t.tx_data[0] = cmd;
    t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    return spi_device_polling_transmit(spi_dev_, &t);
}

esp_err_t RadioCc1101::write_reg(uint8_t addr, uint8_t val) {
    if (!spi_dev_) return ESP_ERR_INVALID_STATE;
    spi_transaction_t t = {};
    t.length = 16;
    t.tx_data[0] = addr & 0x3F;
    t.tx_data[1] = val;
    t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    return spi_device_polling_transmit(spi_dev_, &t);
}

esp_err_t RadioCc1101::read_status(uint8_t addr, uint8_t* val) {
    if (!spi_dev_ || !val) return ESP_ERR_INVALID_ARG;
    spi_transaction_t t = {};
    t.length = 16;
    t.tx_data[0] = addr | 0xC0;  // Read + Burst bit selects Status Register
    t.tx_data[1] = 0x00;
    t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    esp_err_t err = spi_device_polling_transmit(spi_dev_, &t);
    if (err == ESP_OK) *val = t.rx_data[1];
    return err;
}

void RadioCc1101::select_rf_switch(uint64_t freq_hz) {
    if (!power_gov_ || !power_gov_->kbd_expander()) return;
    Xl95x5* xl = power_gov_->kbd_expander();
    // Verified truth table from LilyGO TDisplayP4Driver::SetCc1101RfSwitch:
    //   315 MHz:     SW0=0, SW1=1
    //   433/434 MHz: SW0=1, SW1=1
    //   868/915 MHz: SW0=1, SW1=0
    if (freq_hz < 380000000ULL) {
        xl->write_pin(p4_pins::kKbdXlCc1101Sw0, false);
        xl->write_pin(p4_pins::kKbdXlCc1101Sw1, true);
    } else if (freq_hz < 600000000ULL) {
        xl->write_pin(p4_pins::kKbdXlCc1101Sw0, true);
        xl->write_pin(p4_pins::kKbdXlCc1101Sw1, true);
    } else {
        xl->write_pin(p4_pins::kKbdXlCc1101Sw0, true);
        xl->write_pin(p4_pins::kKbdXlCc1101Sw1, false);
    }
}

void RadioCc1101::tune_raw(uint64_t freq_hz) {
    // 26 MHz crystal: FREQ = freq_hz * 2^16 / 26e6
    uint32_t f = static_cast<uint32_t>((freq_hz << 16) / 26000000ULL);
    write_reg(kRegFreq2, (f >> 16) & 0xFF);
    write_reg(kRegFreq1, (f >> 8) & 0xFF);
    write_reg(kRegFreq0, f & 0xFF);
}

float RadioCc1101::read_rssi_dbm() {
    uint8_t raw = 0;
    if (read_status(kRegRssi, &raw) != ESP_OK) return -120.0f;
    int rssi_dec = (raw >= 128) ? (static_cast<int>(raw) - 256) : static_cast<int>(raw);
    return (static_cast<float>(rssi_dec) * 0.5f) - 74.0f;
}

esp_err_t RadioCc1101::power_on() {
    if (powered_) return ESP_OK;
    if (!power_gov_ || !power_gov_->kbd_expander()) {
        snprintf(status_, sizeof(status_), "Keyboard T-MixRF not detected");
        return ESP_ERR_NOT_FOUND;
    }

    // Power ON T-MixRF expansion rail via XL9555 IO0
    power_gov_->set_kbd_rf_power(true);

    if (!spi_dev_) {
        spi_device_interface_config_t dev_cfg = {};
        dev_cfg.clock_speed_hz = 4000000;
        dev_cfg.mode = 0;
        dev_cfg.spics_io_num = p4_pins::kCc1101Cs;
        dev_cfg.queue_size = 2;
        esp_err_t err = spi_bus_add_device(spi_host_, &dev_cfg, &spi_dev_);
        if (err != ESP_OK) {
            power_gov_->set_kbd_rf_power(false);
            snprintf(status_, sizeof(status_), "CC1101 SPI init failed");
            return err;
        }
    }

    strobe(kStrobeSres);
    vTaskDelay(pdMS_TO_TICKS(10));

    uint8_t part = 0, ver = 0;
    read_status(kRegPartnum, &part);
    read_status(kRegVersion, &ver);
    if (ver == 0x00 || ver == 0xFF) {
        snprintf(status_, sizeof(status_), "CC1101 chip not responding (ver=0x%02X)", ver);
        power_gov_->set_kbd_rf_power(false);
        return ESP_ERR_NOT_FOUND;
    }

    // Configure for fast Sub-GHz RSSI spectrum sweeping + OOK demod
    write_reg(kRegMcsm0,    0x18);  // Auto-calibrate when going IDLE -> RX
    write_reg(kRegMdmcfg4,  0xC7);  // ~101 kHz RX filter BW
    write_reg(kRegMdmcfg3,  0x83);
    write_reg(kRegMdmcfg2,  0x30);  // ASK/OOK, no preamble/sync required
    write_reg(kRegPktctrl0, 0x32);  // Async serial mode on GDO0
    write_reg(kRegIocfg0,   0x0D);  // GDO0 = Async serial data output
    write_reg(kRegAgcctrl2, 0x07);

    select_rf_switch(center_freq_hz_.load());
    powered_ = true;
    snprintf(status_, sizeof(status_), "CC1101 online (rev 0x%02X, ~16 mA)", ver);
    ESP_LOGI(TAG, "%s", status_);
    return ESP_OK;
}

esp_err_t RadioCc1101::power_off() {
    stop_rx();
    if (powered_ && spi_dev_) {
        strobe(kStrobeSidle);
        strobe(kStrobeSpwd);
    }
    if (power_gov_) {
        power_gov_->set_kbd_rf_power(false);  // Hard power-gate T-MixRF rail!
    }
    powered_ = false;
    snprintf(status_, sizeof(status_), "CC1101 OFF (T-MixRF rail gated)");
    return ESP_OK;
}

esp_err_t RadioCc1101::set_frequency(uint64_t freq_hz) {
    center_freq_hz_.store(freq_hz);
    if (powered_) select_rf_switch(freq_hz);
    return ESP_OK;
}

esp_err_t RadioCc1101::set_sample_rate(uint32_t rate_hz) {
    uint32_t span = (rate_hz < 500000) ? 1000000 : (rate_hz > 16000000 ? 16000000 : rate_hz);
    span_hz_.store(span);
    return ESP_OK;
}

esp_err_t RadioCc1101::set_gain_db(int gain_db) {
    (void)gain_db;
    return ESP_OK;
}

esp_err_t RadioCc1101::start_rx(RadioDataCallback cb) {
    if (!powered_) return ESP_ERR_INVALID_STATE;
    stop_rx();
    cb_ = std::move(cb);
    streaming_.store(true);
    xTaskCreatePinnedToCore(rx_task_trampoline, "cc1101_rx", 8192, this, 4, &rx_task_, 1);
    return ESP_OK;
}

esp_err_t RadioCc1101::stop_rx() {
    streaming_.store(false);
    if (rx_task_) {
        for (int i = 0; i < 40 && rx_task_ != nullptr; ++i) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    return ESP_OK;
}

esp_err_t RadioCc1101::capture_ook_pulses(uint64_t freq_hz, int32_t* out_pulses_us, size_t max_pulses,
                                          size_t* out_count, uint32_t duration_ms) {
    if (!powered_ || !out_pulses_us || !out_count || max_pulses == 0) return ESP_ERR_INVALID_STATE;
    capture_busy_.store(true);
    vTaskDelay(pdMS_TO_TICKS(15));

    strobe(kStrobeSidle);
    select_rf_switch(freq_hz);
    tune_raw(freq_hz);
    strobe(kStrobeSrx);
    vTaskDelay(pdMS_TO_TICKS(2));

    size_t count = 0;
    int64_t t_end = esp_timer_get_time() + static_cast<int64_t>(duration_ms) * 1000LL;
    int last_lvl = gpio_get_level(static_cast<gpio_num_t>(p4_pins::kCc1101Gdo0));
    int64_t t_edge = esp_timer_get_time();

    while (esp_timer_get_time() < t_end && count < max_pulses) {
        int lvl = gpio_get_level(static_cast<gpio_num_t>(p4_pins::kCc1101Gdo0));
        if (lvl != last_lvl) {
            int64_t now = esp_timer_get_time();
            int32_t dt = static_cast<int32_t>(now - t_edge);
            if (dt >= 40 && dt <= 250000) {
                out_pulses_us[count++] = last_lvl ? dt : -dt;
            }
            last_lvl = lvl;
            t_edge = now;
        }
    }

    strobe(kStrobeSidle);
    *out_count = count;
    capture_busy_.store(false);
    return ESP_OK;
}

void RadioCc1101::rx_task_trampoline(void* arg) {
    static_cast<RadioCc1101*>(arg)->rx_task_loop();
}

void RadioCc1101::rx_task_loop() {
    constexpr int kBins = 128;
    float bins[kBins];

    while (streaming_.load()) {
        if (capture_busy_.load()) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        uint64_t fc = center_freq_hz_.load();
        uint32_t span = span_hz_.load();
        uint64_t f_start = (fc > span / 2) ? (fc - span / 2) : 300000000ULL;
        uint64_t step = span / kBins;
        if (step < 5000) step = 5000;

        select_rf_switch(fc);

        for (int i = 0; i < kBins && streaming_.load() && !capture_busy_.load(); ++i) {
            uint64_t f = f_start + static_cast<uint64_t>(i) * step;
            strobe(kStrobeSidle);
            tune_raw(f);
            strobe(kStrobeSrx);
            esp_rom_delay_us(320);
            bins[i] = read_rssi_dbm();
        }
        strobe(kStrobeSidle);

        if (streaming_.load() && !capture_busy_.load() && cb_) {
            RadioDataPacket pkt;
            pkt.format = SampleFormat::kSpectrumDbm;
            pkt.center_freq_hz = fc;
            pkt.sample_rate_hz = span;
            pkt.span_hz = span;
            pkt.data = bins;
            pkt.count = kBins;
            cb_(pkt);
        }

        vTaskDelay(pdMS_TO_TICKS(35));
    }

    strobe(kStrobeSidle);
    rx_task_ = nullptr;
    vTaskDelete(nullptr);
}
