#pragma once

#include "radio/radio_types.h"
#include <cstddef>
#include <cstdint>

enum class AnalogMod : uint8_t {
    kWfm = 0,  // Broadcast FM (75-200 kHz deviation)
    kNfm = 1,  // Narrowband FM (voice/VHF/UHF/GMRS/NOAA)
    kAm  = 2,  // AM envelope (airband / broadcast)
};

// Lightweight integer-friendly IQ -> 24 kHz Mono PCM Analog Demodulator.
// Designed for low CPU load on ESP32-P4 so battery draw stays minimal.
class DemodAnalog {
public:
    void reset();
    void set_mode(AnalogMod mode) { mode_ = mode; }
    AnalogMod mode() const { return mode_; }
    void set_squelch_db(float sq_db) { squelch_db_ = sq_db; }
    float squelch_db() const { return squelch_db_; }
    float signal_db() const { return signal_db_; }
    bool squelch_open() const { return squelch_open_; }

    // Process incoming IQ packet and generate 24 kHz mono int16 PCM samples.
    // Returns number of PCM samples written to `pcm_out`.
    size_t process(const RadioDataPacket& pkt, int16_t* pcm_out, size_t max_pcm, uint32_t audio_rate_hz = 24000);

    static const char* mode_name(AnalogMod m);

private:
    AnalogMod mode_ = AnalogMod::kWfm;
    float prev_i_ = 0.0f;
    float prev_q_ = 0.0f;
    float deemph_ = 0.0f;
    float dc_avg_ = 0.0f;
    float squelch_db_ = -85.0f;
    float signal_db_ = -110.0f;
    bool squelch_open_ = false;
};
