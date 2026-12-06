#pragma once

#include "board/sd_storage.h"
#include "esp_err.h"
#include "radio/radio_cc1101.h"
#include <cstddef>
#include <cstdint>

// Sub-GHz Flipper Zero `.sub` RAW Capture Manager.
// Uses CC1101 OOK pulse capture on GDO0 and writes standard Flipper `.sub` files
// to the on-demand power-gated SD card (/sdcard/sdr_lp/cap_XXXX.sub).
class SubGhzCapture {
public:
    static constexpr size_t kMaxPulses = 2048;

    esp_err_t capture_and_save(RadioCc1101* cc1101, SdStorage* sd, uint64_t freq_hz);

    size_t last_pulse_count() const { return last_count_; }
    const int32_t* last_pulses() const { return pulses_; }
    const char* last_status() const { return status_; }

private:
    int32_t pulses_[kMaxPulses] = {};
    size_t last_count_ = 0;
    uint32_t file_seq_ = 1;
    char status_[96] = "Ready (press R or REC to capture OOK)";
};
