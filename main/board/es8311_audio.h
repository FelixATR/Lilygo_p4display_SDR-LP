#pragma once

#include "board/xl95x5.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_err.h"
#include <cstddef>
#include <cstdint>

// Power-gated ES8311 + NS4150B Audio Output Driver.
// Keeps XL9535 IO6 (AUDIO_POWER_EN) = 0 whenever muted so the speaker amplifier
// draws 0 mA on battery! Only brings up I2S + ES8311 when user explicitly unmutes.
class Es8311Audio {
public:
    ~Es8311Audio();

    void attach(i2c_master_bus_handle_t aux_i2c_bus, Xl95x5* host_expander);

    // Power ON amplifier + configure ES8311 + start I2S at requested sample rate (default 24 kHz)
    esp_err_t enable(uint32_t sample_rate_hz = 24000, uint8_t volume_pct = 55);

    // Immediately mute, stop I2S, sleep ES8311, and cut XL9535 IO6 power!
    esp_err_t disable();

    esp_err_t set_volume(uint8_t volume_pct);
    uint8_t volume() const { return volume_pct_; }
    bool is_enabled() const { return enabled_; }
    uint32_t sample_rate() const { return sample_rate_; }

    // Write mono int16 PCM samples (internally duplicated to stereo I2S frames)
    esp_err_t write_mono_pcm(const int16_t* samples, size_t count, uint32_t timeout_ms = 20);

private:
    esp_err_t write_reg(uint8_t reg, uint8_t val);
    esp_err_t configure_codec(uint32_t sample_rate_hz, uint8_t volume_pct);

    i2c_master_bus_handle_t i2c_bus_ = nullptr;
    i2c_master_dev_handle_t codec_dev_ = nullptr;
    Xl95x5* expander_ = nullptr;
    i2s_chan_handle_t tx_chan_ = nullptr;

    bool enabled_ = false;
    uint32_t sample_rate_ = 24000;
    uint8_t volume_pct_ = 55;
};
