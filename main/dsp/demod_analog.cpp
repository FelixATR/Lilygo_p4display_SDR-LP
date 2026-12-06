#include "dsp/demod_analog.h"
#include <algorithm>
#include <cmath>

const char* DemodAnalog::mode_name(AnalogMod m) {
    switch (m) {
        case AnalogMod::kWfm: return "WFM";
        case AnalogMod::kNfm: return "NFM";
        case AnalogMod::kAm:  return "AM";
        default:              return "?";
    }
}

void DemodAnalog::reset() {
    prev_i_ = 0.0f;
    prev_q_ = 0.0f;
    deemph_ = 0.0f;
    dc_avg_ = 0.0f;
}

size_t DemodAnalog::process(const RadioDataPacket& pkt, int16_t* pcm_out, size_t max_pcm, uint32_t audio_rate_hz) {
    if (!pkt.data || pkt.count == 0 || !pcm_out || max_pcm == 0 || audio_rate_hz == 0) return 0;
    if (pkt.format != SampleFormat::kIqU8 && pkt.format != SampleFormat::kIqS8) return 0;

    // Stage 1: boxcar decimation from RF sample rate down to channel rate (~192 kHz for WFM, ~24 kHz for NFM/AM)
    uint32_t target_if = (mode_ == AnalogMod::kWfm) ? 192000U : audio_rate_hz;
    uint32_t dec1 = std::max<uint32_t>(1U, pkt.sample_rate_hz / target_if);
    uint32_t audio_dec = (mode_ == AnalogMod::kWfm) ? std::max<uint32_t>(1U, (pkt.sample_rate_hz / dec1) / audio_rate_hz) : 1U;

    const bool is_u8 = (pkt.format == SampleFormat::kIqU8);
    const uint8_t* u8 = static_cast<const uint8_t*>(pkt.data);
    const int8_t*  s8 = static_cast<const int8_t*>(pkt.data);

    size_t out_n = 0;
    float pwr_sum = 0.0f;
    size_t pwr_cnt = 0;

    float audio_acc = 0.0f;
    uint32_t audio_cnt = 0;

    for (size_t idx = 0; idx + dec1 <= pkt.count && out_n < max_pcm; idx += dec1) {
        float acc_i = 0.0f;
        float acc_q = 0.0f;
        for (uint32_t k = 0; k < dec1; ++k) {
            size_t s = idx + k;
            if (is_u8) {
                acc_i += static_cast<float>(u8[2 * s]) - 127.5f;
                acc_q += static_cast<float>(u8[2 * s + 1]) - 127.5f;
            } else {
                acc_i += static_cast<float>(s8[2 * s]);
                acc_q += static_cast<float>(s8[2 * s + 1]);
            }
        }
        float inv = 1.0f / (128.0f * static_cast<float>(dec1));
        float ci = acc_i * inv;
        float cq = acc_q * inv;

        float mag2 = ci * ci + cq * cq;
        pwr_sum += mag2;
        pwr_cnt++;

        float demod = 0.0f;
        if (mode_ == AnalogMod::kAm) {
            float env = std::sqrtf(mag2 + 1e-10f);
            dc_avg_ = dc_avg_ * 0.995f + env * 0.005f;
            demod = (env - dc_avg_) * 4.0f;
        } else {
            // Polar quadrature discriminator: angle(z[n] * conj(z[n-1]))
            float re = ci * prev_i_ + cq * prev_q_;
            float im = cq * prev_i_ - ci * prev_q_;
            prev_i_ = ci;
            prev_q_ = cq;
            demod = std::atan2f(im, re + 1e-9f) * (mode_ == AnalogMod::kWfm ? 0.45f : 1.6f);
        }

        audio_acc += demod;
        audio_cnt++;
        if (audio_cnt >= audio_dec) {
            float s = audio_acc / static_cast<float>(audio_cnt);
            audio_acc = 0.0f;
            audio_cnt = 0;

            // Simple 1-pole de-emphasis (75 us at 24 kHz)
            deemph_ = deemph_ * 0.65f + s * 0.35f;
            float sample_out = squelch_open_ ? deemph_ : 0.0f;
            int32_t pcm = static_cast<int32_t>(std::clamp(sample_out, -1.0f, 1.0f) * 26000.0f);
            pcm_out[out_n++] = static_cast<int16_t>(pcm);
        }
    }

    if (pwr_cnt > 0) {
        float avg_p = (pwr_sum / static_cast<float>(pwr_cnt)) + 1e-12f;
        signal_db_ = signal_db_ * 0.7f + (10.0f * std::log10f(avg_p) - 10.0f) * 0.3f;
        squelch_open_ = (signal_db_ >= squelch_db_);
    }
    return out_n;
}
