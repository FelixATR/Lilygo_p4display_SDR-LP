#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <cstddef>
#include <cstdint>

struct P25FrameEvent {
    uint16_t nac = 0;
    uint8_t duid = 0;
    const char* duid_name = "";
    int64_t timestamp_ms = 0;
};

// Lightweight P25 Phase 1 C4FM (4800 baud / 9600 bps) Frame Sync & NID Decoder.
// Detects 48-bit P25 Frame Sync (0x5575F5FF77FF), extracts 12-bit NAC & 4-bit DUID
// (HDU, LDU1, LDU2, TDU, TSDU, PDU) from 24 kHz NFM discriminator PCM.
class DecodeP25 {
public:
    static constexpr int kMaxEvents = 16;

    bool init();
    void reset();
    void process_pcm(const int16_t* pcm, size_t count, uint32_t sample_rate_hz = 24000);

    int copy_events(P25FrameEvent* out, int max_count);
    uint32_t frame_count() const { return frame_count_; }

private:
    static const char* duid_to_str(uint8_t duid);
    void push_dibit(uint8_t dibit);

    SemaphoreHandle_t lock_ = nullptr;
    float phase_acc_ = 0.0f;
    float env_scale_ = 4000.0f;

    uint64_t sync_shift_ = 0;
    bool reading_nid_ = false;
    int nid_dibits_ = 0;
    uint64_t nid_acc_ = 0;

    P25FrameEvent ring_[kMaxEvents] = {};
    int ring_head_ = 0;
    int ring_count_ = 0;
    uint32_t frame_count_ = 0;
};
