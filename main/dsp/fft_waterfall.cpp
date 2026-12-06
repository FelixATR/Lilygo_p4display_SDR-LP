#include "dsp/fft_waterfall.h"
#include "board/rm69a10_display.h"
#include "esp_heap_caps.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace {
constexpr float kPi = 3.14159265358979323846f;
}

bool FftWaterfall::init() {
    if (!lock_) lock_ = xSemaphoreCreateMutex();
    if (!lock_) return false;

    for (int i = 0; i < kBins; ++i) {
        hann_[i] = 0.5f * (1.0f - std::cosf((2.0f * kPi * i) / (kBins - 1)));
        smooth_dbm_[i] = -115.0f;
    }

    if (!wf_ring_) {
        wf_ring_ = static_cast<uint16_t*>(heap_caps_calloc(
            static_cast<size_t>(kWaterfallRows) * kBins, sizeof(uint16_t),
            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    }
    return wf_ring_ != nullptr;
}

void FftWaterfall::clear() {
    if (!lock_) return;
    xSemaphoreTake(lock_, portMAX_DELAY);
    for (int i = 0; i < kBins; ++i) smooth_dbm_[i] = -115.0f;
    if (wf_ring_) {
        std::memset(wf_ring_, 0, static_cast<size_t>(kWaterfallRows) * kBins * sizeof(uint16_t));
    }
    wf_head_ = 0;
    peak_dbm_ = -115.0f;
    peak_bin_ = kBins / 2;
    xSemaphoreGive(lock_);
}

void FftWaterfall::adjust_range(float floor_dbm, float ceil_dbm) {
    floor_dbm_ = floor_dbm;
    ceil_dbm_ = std::max(floor_dbm + 20.0f, ceil_dbm);
}

void FftWaterfall::compute_fft_256(float* re, float* im) {
    // Bit-reversal permutation (N = 256)
    int j = 0;
    for (int i = 1; i < kBins; ++i) {
        int bit = kBins >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            std::swap(re[i], re[j]);
            std::swap(im[i], im[j]);
        }
    }

    // Cooley-Tukey iterative radix-2 DIT FFT
    for (int len = 2; len <= kBins; len <<= 1) {
        float ang = -2.0f * kPi / static_cast<float>(len);
        float wlen_re = std::cosf(ang);
        float wlen_im = std::sinf(ang);
        int half = len >> 1;
        for (int i = 0; i < kBins; i += len) {
            float w_re = 1.0f;
            float w_im = 0.0f;
            for (int k = 0; k < half; ++k) {
                int idx1 = i + k;
                int idx2 = idx1 + half;
                float u_re = re[idx1];
                float u_im = im[idx1];
                float v_re = re[idx2] * w_re - im[idx2] * w_im;
                float v_im = re[idx2] * w_im + im[idx2] * w_re;
                re[idx1] = u_re + v_re;
                im[idx1] = u_im + v_im;
                re[idx2] = u_re - v_re;
                im[idx2] = u_im - v_im;
                float next_re = w_re * wlen_re - w_im * wlen_im;
                w_im = w_re * wlen_im + w_im * wlen_re;
                w_re = next_re;
            }
        }
    }
}

uint16_t FftWaterfall::dbm_to_amoled_color(float dbm) const {
    float t = (dbm - floor_dbm_) / (ceil_dbm_ - floor_dbm_);
    if (t <= 0.12f) return color::kBlack;  // Noise floor stays TRUE BLACK = 0 AMOLED power!
    t = std::clamp((t - 0.12f) / 0.88f, 0.0f, 1.0f);

    uint8_t r = 0, g = 0, b = 0;
    if (t < 0.35f) {
        float u = t / 0.35f;
        b = static_cast<uint8_t>(u * 140.0f);
        g = static_cast<uint8_t>(u * 50.0f);
    } else if (t < 0.70f) {
        float u = (t - 0.35f) / 0.35f;
        b = static_cast<uint8_t>(140.0f * (1.0f - u));
        g = static_cast<uint8_t>(50.0f + u * 185.0f);
        r = static_cast<uint8_t>(u * 40.0f);
    } else {
        float u = (t - 0.70f) / 0.30f;
        r = static_cast<uint8_t>(40.0f + u * 210.0f);
        g = static_cast<uint8_t>(235.0f - u * 140.0f);
        b = static_cast<uint8_t>(u * 30.0f);
    }
    return rgb565(r, g, b);
}

void FftWaterfall::push_dbm_row(const float* bins_dbm) {
    if (!lock_ || !wf_ring_) return;
    xSemaphoreTake(lock_, portMAX_DELAY);

    float max_v = -200.0f;
    int max_i = kBins / 2;
    for (int i = 0; i < kBins; ++i) {
        smooth_dbm_[i] = smooth_dbm_[i] * 0.55f + bins_dbm[i] * 0.45f;
        if (smooth_dbm_[i] > max_v) {
            max_v = smooth_dbm_[i];
            max_i = i;
        }
    }
    peak_dbm_ = max_v;
    peak_bin_ = max_i;

    wf_head_ = (wf_head_ + kWaterfallRows - 1) % kWaterfallRows;
    uint16_t* row = wf_ring_ + static_cast<size_t>(wf_head_) * kBins;
    for (int i = 0; i < kBins; ++i) {
        row[i] = dbm_to_amoled_color(smooth_dbm_[i]);
    }
    xSemaphoreGive(lock_);
}

void FftWaterfall::push_packet(const RadioDataPacket& pkt) {
    if (!lock_ || !pkt.data || pkt.count == 0) return;
    center_hz_ = pkt.center_freq_hz;
    span_hz_ = pkt.span_hz;

    // Use member scratch buffers instead of 3 KB of stack arrays!
    if (pkt.format == SampleFormat::kSpectrumDbm) {
        const float* src = static_cast<const float*>(pkt.data);
        for (int i = 0; i < kBins; ++i) {
            size_t idx = (static_cast<size_t>(i) * pkt.count) / kBins;
            if (idx >= pkt.count) idx = pkt.count - 1;
            work_bins_dbm_[i] = src[idx];
        }
        push_dbm_row(work_bins_dbm_);
        return;
    }

    if (pkt.count < static_cast<size_t>(kBins)) return;

    if (pkt.format == SampleFormat::kIqU8) {
        const uint8_t* iq = static_cast<const uint8_t*>(pkt.data);
        for (int i = 0; i < kBins; ++i) {
            work_re_[i] = (static_cast<float>(iq[2 * i]) - 127.5f) * (1.0f / 128.0f) * hann_[i];
            work_im_[i] = (static_cast<float>(iq[2 * i + 1]) - 127.5f) * (1.0f / 128.0f) * hann_[i];
        }
    } else {
        const int8_t* iq = static_cast<const int8_t*>(pkt.data);
        for (int i = 0; i < kBins; ++i) {
            work_re_[i] = static_cast<float>(iq[2 * i]) * (1.0f / 128.0f) * hann_[i];
            work_im_[i] = static_cast<float>(iq[2 * i + 1]) * (1.0f / 128.0f) * hann_[i];
        }
    }

    compute_fft_256(work_re_, work_im_);

    // FFT shift: negative frequencies on left, DC in center, positive on right
    for (int i = 0; i < kBins; ++i) {
        int src_i = (i + kBins / 2) & (kBins - 1);
        float p = (work_re_[src_i] * work_re_[src_i] + work_im_[src_i] * work_im_[src_i]) * (1.0f / (kBins * kBins)) + 1e-12f;
        work_bins_dbm_[i] = 10.0f * std::log10f(p) - 20.0f;
    }
    push_dbm_row(work_bins_dbm_);
}

void FftWaterfall::copy_spectrum(float* dst_dbm, float* peak_dbm_out, int* peak_bin_out) {
    if (!lock_) return;
    xSemaphoreTake(lock_, portMAX_DELAY);
    if (dst_dbm) std::memcpy(dst_dbm, smooth_dbm_, sizeof(smooth_dbm_));
    if (peak_dbm_out) *peak_dbm_out = peak_dbm_;
    if (peak_bin_out) *peak_bin_out = peak_bin_;
    xSemaphoreGive(lock_);
}

void FftWaterfall::copy_waterfall_row(int age_row, uint16_t* dst_rgb565) {
    if (!lock_ || !wf_ring_ || !dst_rgb565 || age_row < 0 || age_row >= kWaterfallRows) return;
    xSemaphoreTake(lock_, portMAX_DELAY);
    int row_idx = (wf_head_ + age_row) % kWaterfallRows;
    std::memcpy(dst_rgb565, wf_ring_ + static_cast<size_t>(row_idx) * kBins, kBins * sizeof(uint16_t));
    xSemaphoreGive(lock_);
}
