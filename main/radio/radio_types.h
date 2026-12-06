#pragma once

#include "esp_err.h"
#include <cstddef>
#include <cstdint>
#include <functional>

enum class RadioId : uint8_t {
    kOff = 0,
    kOnboardLora,  // SX1262 or LR2021 on SPI2
    kKbdCc1101,    // Keyboard T-MixRF CC1101 Sub-GHz (300-928 MHz)
    kKbdNrf24,     // Keyboard T-MixRF nRF24L01 (2.400-2.525 GHz)
    kUsbRtlSdr,    // External USB RTL-SDR (RTL2832U + R820T2/R828D)
    kUsbHackRf,    // External USB HackRF One (1 MHz - 6 GHz)
};

enum class SampleFormat : uint8_t {
    kIqU8 = 0,        // Interleaved unsigned 8-bit I, Q (offset 127.5) — RTL-SDR
    kIqS8 = 1,        // Interleaved signed 8-bit I, Q — HackRF / LR2021
    kSpectrumDbm = 2, // Pre-swept float dBm array across span — SX1262 / CC1101 / nRF24
};

struct RadioDataPacket {
    SampleFormat format = SampleFormat::kSpectrumDbm;
    uint64_t center_freq_hz = 0;
    uint32_t sample_rate_hz = 0;
    uint32_t span_hz = 0;
    const void* data = nullptr;
    size_t count = 0;  // Number of complex IQ samples or number of float dBm bins
};

struct RadioCaps {
    const char* short_name;
    const char* full_name;
    uint64_t min_freq_hz;
    uint64_t max_freq_hz;
    bool supports_iq;
    bool requires_usb_vbus;
    uint16_t typ_ma;
};

using RadioDataCallback = std::function<void(const RadioDataPacket& pkt)>;

class IRadioBackend {
public:
    virtual ~IRadioBackend() = default;

    virtual RadioId id() const = 0;
    virtual RadioCaps caps() const = 0;

    virtual esp_err_t power_on() = 0;
    virtual esp_err_t power_off() = 0;
    virtual esp_err_t set_frequency(uint64_t freq_hz) = 0;
    virtual esp_err_t set_sample_rate(uint32_t rate_hz) = 0;
    virtual esp_err_t set_gain_db(int gain_db) = 0;

    virtual esp_err_t start_rx(RadioDataCallback cb) = 0;
    virtual esp_err_t stop_rx() = 0;

    virtual bool is_powered() const = 0;
    virtual bool is_streaming() const = 0;
    virtual const char* status_text() const = 0;
};
