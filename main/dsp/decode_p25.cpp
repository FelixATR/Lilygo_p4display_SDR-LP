#include "dsp/decode_p25.h"
#include "esp_timer.h"
#include <cmath>

namespace {
constexpr uint64_t kP25FrameSync = 0x5575F5FF77FFULL;  // 48-bit C4FM Frame Sync
constexpr uint64_t kMask48       = 0xFFFFFFFFFFFFULL;
}  // namespace

const char* DecodeP25::duid_to_str(uint8_t duid) {
    switch (duid & 0x0F) {
        case 0x0: return "HDU (Voice Hdr)";
        case 0x3: return "TDU (Term)";
        case 0x5: return "LDU1 (Voice 1)";
        case 0x7: return "TSDU (Trunking)";
        case 0xA: return "LDU2 (Voice 2)";
        case 0xC: return "PDU (Packet)";
        case 0xF: return "TDULC (Term LC)";
        default:  return "UNK";
    }
}

bool DecodeP25::init() {
    if (!lock_) lock_ = xSemaphoreCreateMutex();
    return lock_ != nullptr;
}

void DecodeP25::reset() {
    if (!lock_) return;
    xSemaphoreTake(lock_, portMAX_DELAY);
    phase_acc_ = 0.0f;
    sync_shift_ = 0;
    reading_nid_ = false;
    nid_dibits_ = 0;
    nid_acc_ = 0;
    xSemaphoreGive(lock_);
}

void DecodeP25::push_dibit(uint8_t dibit) {
    if (!reading_nid_) {
        sync_shift_ = ((sync_shift_ << 2) | (dibit & 0x03U)) & kMask48;
        int err = __builtin_popcountll(sync_shift_ ^ kP25FrameSync);
        if (err <= 4) {
            reading_nid_ = true;
            nid_dibits_ = 0;
            nid_acc_ = 0;
        }
        return;
    }

    nid_acc_ = (nid_acc_ << 2) | (dibit & 0x03U);
    nid_dibits_++;
    if (nid_dibits_ >= 8) {  // First 16 bits of NID = 12-bit NAC + 4-bit DUID
        uint16_t raw16 = static_cast<uint16_t>(nid_acc_ & 0xFFFFU);
        P25FrameEvent ev;
        ev.nac = (raw16 >> 4) & 0x0FFFU;
        ev.duid = static_cast<uint8_t>(raw16 & 0x0FU);
        ev.duid_name = duid_to_str(ev.duid);
        ev.timestamp_ms = esp_timer_get_time() / 1000LL;

        ring_[ring_head_] = ev;
        ring_head_ = (ring_head_ + 1) % kMaxEvents;
        if (ring_count_ < kMaxEvents) ring_count_++;
        frame_count_++;

        reading_nid_ = false;
        sync_shift_ = 0;
    }
}

void DecodeP25::process_pcm(const int16_t* pcm, size_t count, uint32_t sample_rate_hz) {
    if (!lock_ || !pcm || count == 0 || sample_rate_hz == 0) return;
    // 4800 symbols/sec (5 samples/symbol at 24 kHz)
    float sps = static_cast<float>(sample_rate_hz) / 4800.0f;

    xSemaphoreTake(lock_, portMAX_DELAY);
    for (size_t i = 0; i < count; ++i) {
        float v = static_cast<float>(pcm[i]);
        float av = std::fabs(v);
        env_scale_ = env_scale_ * 0.995f + av * 0.005f;
        if (env_scale_ < 500.0f) env_scale_ = 500.0f;

        phase_acc_ += 1.0f;
        if (phase_acc_ >= sps) {
            phase_acc_ -= sps;
            // 4-level C4FM slicer: +3 -> 01, +1 -> 00, -1 -> 10, -3 -> 11
            float thresh = env_scale_ * 1.15f;
            uint8_t dibit = 0;
            if (v >= thresh)       dibit = 0x01;
            else if (v >= 0.0f)    dibit = 0x00;
            else if (v >= -thresh) dibit = 0x02;
            else                   dibit = 0x03;
            push_dibit(dibit);
        }
    }
    xSemaphoreGive(lock_);
}

int DecodeP25::copy_events(P25FrameEvent* out, int max_count) {
    if (!lock_ || !out || max_count <= 0) return 0;
    xSemaphoreTake(lock_, portMAX_DELAY);
    int n = (ring_count_ < max_count) ? ring_count_ : max_count;
    for (int i = 0; i < n; ++i) {
        int idx = (ring_head_ - 1 - i + kMaxEvents * 4) % kMaxEvents;
        out[i] = ring_[idx];
    }
    xSemaphoreGive(lock_);
    return n;
}
