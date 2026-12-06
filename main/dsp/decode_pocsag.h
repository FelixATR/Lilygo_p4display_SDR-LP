#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <cstddef>
#include <cstdint>

struct PocsagMessage {
    uint32_t address = 0;
    uint8_t func = 0;
    uint16_t baud = 1200;
    int64_t timestamp_ms = 0;
    char text[96] = {};
};

// Lightweight POCSAG (512 / 1200 / 2400 baud) FSK Pager Decoder.
// Consumes demodulated NFM discriminator PCM samples (24 kHz).
class DecodePocsag {
public:
    static constexpr int kMaxMessages = 16;

    bool init();
    void reset();
    void set_baud(uint16_t baud);
    uint16_t baud() const { return baud_; }

    void process_pcm(const int16_t* pcm, size_t count, uint32_t sample_rate_hz = 24000);
    int copy_messages(PocsagMessage* out, int max_count);
    uint32_t sync_count() const { return sync_count_; }

private:
    static bool check_bch_parity(uint32_t cw);
    void push_bit(uint8_t bit);
    void handle_codeword(uint32_t cw);
    void flush_current_msg();

    SemaphoreHandle_t lock_ = nullptr;
    uint16_t baud_ = 1200;
    float phase_acc_ = 0.0f;
    uint32_t shift_reg_ = 0;
    bool synced_ = false;
    int bit_in_word_ = 0;
    int word_in_batch_ = 0;

    bool in_msg_ = false;
    uint32_t cur_addr_ = 0;
    uint8_t cur_func_ = 0;
    uint32_t char_bits_ = 0;
    int char_bit_cnt_ = 0;
    char cur_text_[96] = {};
    int cur_text_len_ = 0;

    PocsagMessage ring_[kMaxMessages] = {};
    int ring_head_ = 0;
    int ring_count_ = 0;
    uint32_t sync_count_ = 0;
};
