#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "radio/radio_types.h"
#include <cstdint>

// Low-power 256-bin Spectrum + Waterfall Engine.
// Accepts both complex I/Q streams (RTL-SDR, HackRF) and pre-swept dBm arrays
// (SX1262/LR2021, CC1101, nRF24) and produces a true-black-biased AMOLED palette.
class FftWaterfall {
public:
    static constexpr int kBins = 256;
    static constexpr int kWaterfallRows = 220;

    bool init();
    void clear();

    void push_packet(const RadioDataPacket& pkt);

    // Thread-safe snapshot for the UI renderer
    void copy_spectrum(float* dst_dbm, float* peak_dbm_out, int* peak_bin_out);
    void copy_waterfall_row(int age_row, uint16_t* dst_rgb565);

    uint64_t last_center_hz() const { return center_hz_; }
    uint32_t last_span_hz() const { return span_hz_; }
    float floor_dbm() const { return floor_dbm_; }
    float ceil_dbm() const { return ceil_dbm_; }
    void adjust_range(float floor_dbm, float ceil_dbm);

private:
    void compute_fft_256(float* re, float* im);
    void push_dbm_row(const float* bins_dbm);
    uint16_t dbm_to_amoled_color(float dbm) const;

    SemaphoreHandle_t lock_ = nullptr;
    float hann_[kBins] = {};
    float work_bins_dbm_[kBins] = {};
    float work_re_[kBins] = {};
    float work_im_[kBins] = {};
    float smooth_dbm_[kBins] = {};
    float peak_dbm_ = -110.0f;
    int peak_bin_ = kBins / 2;

    uint16_t* wf_ring_ = nullptr;  // PSRAM: kWaterfallRows * kBins RGB565
    int wf_head_ = 0;

    uint64_t center_hz_ = 0;
    uint32_t span_hz_ = 0;
    float floor_dbm_ = -110.0f;
    float ceil_dbm_ = -35.0f;
};
