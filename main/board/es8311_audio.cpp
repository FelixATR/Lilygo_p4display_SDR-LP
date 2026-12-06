#include "board/es8311_audio.h"
#include "board/p4_pins.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>

namespace {
constexpr const char* TAG = "es8311";
}  // namespace

Es8311Audio::~Es8311Audio() {
    disable();
}

void Es8311Audio::attach(i2c_master_bus_handle_t aux_i2c_bus, Xl95x5* host_expander) {
    i2c_bus_ = aux_i2c_bus;
    expander_ = host_expander;
    if (expander_ && expander_->is_ready()) {
        // Ensure amplifier rail is hard OFF at attach
        expander_->config_output(p4_pins::kXlAudioPowerEn, false);
    }
}

esp_err_t Es8311Audio::write_reg(uint8_t reg, uint8_t val) {
    if (!codec_dev_) return ESP_ERR_INVALID_STATE;
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(codec_dev_, buf, sizeof(buf), 40);
}

esp_err_t Es8311Audio::configure_codec(uint32_t sample_rate_hz, uint8_t volume_pct) {
    (void)sample_rate_hz;
    // Minimal ES8311 DAC playback bringup (MCLK = 256 * Fs, 16-bit I2S standard)
    const uint8_t init_seq[][2] = {
        {0x00, 0x1F},  // Reset
        {0x00, 0x80},  // Power up / CSM on
        {0x01, 0x3F},  // Clocks on (MCLK from pin)
        {0x02, 0x00},  // Pre-div = 1
        {0x03, 0x10},  // fs mode
        {0x04, 0x10},  // DAC OSR
        {0x05, 0x00},  // CLK div
        {0x06, 0x03},  // BCLK div
        {0x07, 0x00},
        {0x08, 0xFF},  // LRCK div (256 * Fs)
        {0x09, 0x0C},  // SDP IN: 16-bit I2S
        {0x0A, 0x0C},  // SDP OUT: 16-bit I2S
        {0x0D, 0x01},  // System power up analog
        {0x0E, 0x02},  // Enable analog PGA/DAC
        {0x12, 0x00},  // Enable DAC
        {0x13, 0x10},  // Enable output driver
        {0x1C, 0x6A},  // DC offset cancel
        {0x31, 0x00},  // Unmute DAC
        {0x37, 0x08},  // DAC ramp rate
    };
    for (const auto& kv : init_seq) {
        esp_err_t err = write_reg(kv[0], kv[1]);
        if (err != ESP_OK) return err;
        if (kv[0] == 0x00 && kv[1] == 0x1F) vTaskDelay(pdMS_TO_TICKS(15));
    }
    return set_volume(volume_pct);
}

esp_err_t Es8311Audio::enable(uint32_t sample_rate_hz, uint8_t volume_pct) {
    if (enabled_) {
        return set_volume(volume_pct);
    }
    if (!i2c_bus_ || !expander_ || !expander_->is_ready()) {
        return ESP_ERR_INVALID_STATE;
    }

    // 1. Power ON audio rail via XL9535 IO6 and allow caps to charge smoothly
    expander_->write_pin(p4_pins::kXlAudioPowerEn, true);
    vTaskDelay(pdMS_TO_TICKS(25));

    // 2. Add ES8311 I2C handle if needed
    if (!codec_dev_) {
        i2c_device_config_t cfg = {};
        cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        cfg.device_address = p4_pins::kAddrEs8311;
        cfg.scl_speed_hz = 100000;
        esp_err_t err = i2c_master_bus_add_device(i2c_bus_, &cfg, &codec_dev_);
        if (err != ESP_OK) {
            expander_->write_pin(p4_pins::kXlAudioPowerEn, false);
            return err;
        }
    }

    // 3. Configure I2S0 TX channel
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(p4_pins::kAudioI2sPort, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 6;
    chan_cfg.dma_frame_num = 256;
    chan_cfg.auto_clear = true;
    esp_err_t err = i2s_new_channel(&chan_cfg, &tx_chan_, nullptr);
    if (err != ESP_OK) {
        expander_->write_pin(p4_pins::kXlAudioPowerEn, false);
        return err;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate_hz),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = static_cast<gpio_num_t>(p4_pins::kAudioMclk),
            .bclk = static_cast<gpio_num_t>(p4_pins::kAudioBclk),
            .ws   = static_cast<gpio_num_t>(p4_pins::kAudioWs),
            .dout = static_cast<gpio_num_t>(p4_pins::kAudioDout),
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = {false, false, false},
        },
    };
    err = i2s_channel_init_std_mode(tx_chan_, &std_cfg);
    if (err != ESP_OK) {
        i2s_del_channel(tx_chan_);
        tx_chan_ = nullptr;
        expander_->write_pin(p4_pins::kXlAudioPowerEn, false);
        return err;
    }

    err = i2s_channel_enable(tx_chan_);
    if (err != ESP_OK) {
        i2s_del_channel(tx_chan_);
        tx_chan_ = nullptr;
        expander_->write_pin(p4_pins::kXlAudioPowerEn, false);
        return err;
    }

    err = configure_codec(sample_rate_hz, volume_pct);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ES8311 I2C init failed (%s), tearing down audio rail", esp_err_to_name(err));
        disable();
        return err;
    }

    sample_rate_ = sample_rate_hz;
    volume_pct_ = volume_pct;
    enabled_ = true;
    ESP_LOGI(TAG, "Audio ON (%lu Hz, vol %u%%)", static_cast<unsigned long>(sample_rate_), volume_pct_);
    return ESP_OK;
}

esp_err_t Es8311Audio::disable() {
    if (codec_dev_) {
        write_reg(0x31, 0x60);  // Mute DAC
        write_reg(0x32, 0x00);  // Volume 0
        write_reg(0x0D, 0xFC);  // Power down analog
        write_reg(0x00, 0x00);  // Sleep
    }
    if (tx_chan_) {
        i2s_channel_disable(tx_chan_);
        i2s_del_channel(tx_chan_);
        tx_chan_ = nullptr;
    }
    if (expander_ && expander_->is_ready()) {
        expander_->write_pin(p4_pins::kXlAudioPowerEn, false);
    }
    if (enabled_) {
        ESP_LOGI(TAG, "Audio OFF (NS4150B + ES8311 power-gated)");
    }
    enabled_ = false;
    return ESP_OK;
}

esp_err_t Es8311Audio::set_volume(uint8_t volume_pct) {
    volume_pct = std::min<uint8_t>(volume_pct, 100);
    volume_pct_ = volume_pct;
    if (!codec_dev_) return ESP_OK;
    // Cap max DAC gain at ~85% (0xC0) so NS4150B speaker peaks don't sag battery
    uint8_t reg_val = (volume_pct == 0) ? 0x00 : static_cast<uint8_t>(0x60 + (volume_pct * 0x60) / 100);
    return write_reg(0x32, reg_val);
}

esp_err_t Es8311Audio::write_mono_pcm(const int16_t* samples, size_t count, uint32_t timeout_ms) {
    if (!enabled_ || !tx_chan_ || !samples || count == 0) return ESP_ERR_INVALID_STATE;
    int16_t stereo[256];
    size_t idx = 0;
    while (idx < count) {
        size_t chunk = std::min<size_t>(count - idx, 128);
        for (size_t i = 0; i < chunk; ++i) {
            stereo[2 * i]     = samples[idx + i];
            stereo[2 * i + 1] = samples[idx + i];
        }
        size_t written = 0;
        esp_err_t err = i2s_channel_write(
            tx_chan_, stereo, chunk * 2 * sizeof(int16_t), &written, pdMS_TO_TICKS(timeout_ms));
        if (err != ESP_OK) return err;
        idx += chunk;
    }
    return ESP_OK;
}
