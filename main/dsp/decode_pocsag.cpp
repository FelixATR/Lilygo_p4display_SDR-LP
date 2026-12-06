#include "dsp/decode_pocsag.h"
#include "esp_timer.h"
#include <cstdio>
#include <cstring>

namespace {
constexpr uint32_t kSyncWord = 0x7CD215D8U;
constexpr uint32_t kIdleWord = 0x7A89C197U;

int popcount32(uint32_t v) {
    return __builtin_popcount(v);
}
}  // namespace

bool DecodePocsag::init() {
    if (!lock_) lock_ = xSemaphoreCreateMutex();
    return lock_ != nullptr;
}

void DecodePocsag::reset() {
    if (!lock_) return;
    xSemaphoreTake(lock_, portMAX_DELAY);
    phase_acc_ = 0.0f;
    shift_reg_ = 0;
    synced_ = false;
    bit_in_word_ = 0;
    word_in_batch_ = 0;
    in_msg_ = false;
    cur_text_len_ = 0;
    char_bits_ = 0;
    char_bit_cnt_ = 0;
    xSemaphoreGive(lock_);
}

void DecodePocsag::set_baud(uint16_t baud) {
    if (baud == 512 || baud == 1200 || baud == 2400) {
        baud_ = baud;
        reset();
    }
}

bool DecodePocsag::check_bch_parity(uint32_t cw) {
    // Even parity over all 32 bits
    if ((popcount32(cw) & 1) != 0) return false;
    // BCH(31,21) generator polynomial 0x769 (x^10 + x^9 + x^8 + x^6 + x^5 + x^3 + 1)
    uint32_t rem = cw >> 1;
    for (int i = 30; i >= 10; --i) {
        if (rem & (1U << i)) {
            rem ^= (0x769U << (i - 10));
        }
    }
    return (rem & 0x3FFU) == 0;
}

void DecodePocsag::flush_current_msg() {
    if (!in_msg_) return;
    cur_text_[cur_text_len_] = '\0';

    PocsagMessage m;
    m.address = cur_addr_;
    m.func = cur_func_;
    m.baud = baud_;
    m.timestamp_ms = esp_timer_get_time() / 1000LL;
    if (cur_text_len_ > 0) {
        snprintf(m.text, sizeof(m.text), "%s", cur_text_);
    } else {
        snprintf(m.text, sizeof(m.text), "[TONE ONLY]");
    }

    ring_[ring_head_] = m;
    ring_head_ = (ring_head_ + 1) % kMaxMessages;
    if (ring_count_ < kMaxMessages) ring_count_++;

    in_msg_ = false;
    cur_text_len_ = 0;
    char_bits_ = 0;
    char_bit_cnt_ = 0;
}

void DecodePocsag::handle_codeword(uint32_t cw) {
    if (cw == kSyncWord) {
        word_in_batch_ = 0;
        sync_count_++;
        return;
    }
    if (cw == kIdleWord) {
        flush_current_msg();
        return;
    }
    if (!check_bch_parity(cw)) return;

    bool is_msg = (cw & 0x80000000U) != 0;
    if (!is_msg) {
        flush_current_msg();
        int frame = (word_in_batch_ >> 1) & 0x07;
        uint32_t addr18 = (cw >> 13) & 0x3FFFFU;
        cur_addr_ = (addr18 << 3) | static_cast<uint32_t>(frame);
        cur_func_ = static_cast<uint8_t>((cw >> 11) & 0x03U);
        in_msg_ = true;
        cur_text_len_ = 0;
        char_bits_ = 0;
        char_bit_cnt_ = 0;
    } else if (in_msg_) {
        // 20 payload bits (MSB first), 7-bit LSB-first ASCII characters
        uint32_t payload = (cw >> 11) & 0xFFFFFU;
        for (int b = 19; b >= 0; --b) {
            uint32_t bit = (payload >> b) & 1U;
            char_bits_ |= (bit << char_bit_cnt_);
            char_bit_cnt_++;
            if (char_bit_cnt_ == 7) {
                char c = static_cast<char>(char_bits_ & 0x7F);
                if (c >= 0x20 && c <= 0x7E && cur_text_len_ < 92) {
                    cur_text_[cur_text_len_++] = c;
                }
                char_bits_ = 0;
                char_bit_cnt_ = 0;
            }
        }
    }
}

void DecodePocsag::push_bit(uint8_t bit) {
    shift_reg_ = (shift_reg_ << 1) | (bit & 1U);
    if (!synced_) {
        if (popcount32(shift_reg_ ^ kSyncWord) <= 2) {
            synced_ = true;
            bit_in_word_ = 0;
            word_in_batch_ = 0;
            sync_count_++;
        }
        return;
    }

    bit_in_word_++;
    if (bit_in_word_ == 32) {
        bit_in_word_ = 0;
        handle_codeword(shift_reg_);
        word_in_batch_++;
        if (word_in_batch_ >= 16) {
            synced_ = false;
            flush_current_msg();
        }
    }
}

void DecodePocsag::process_pcm(const int16_t* pcm, size_t count, uint32_t sample_rate_hz) {
    if (!lock_ || !pcm || count == 0 || sample_rate_hz == 0) return;
    float spb = static_cast<float>(sample_rate_hz) / static_cast<float>(baud_);

    xSemaphoreTake(lock_, portMAX_DELAY);
    for (size_t i = 0; i < count; ++i) {
        phase_acc_ += 1.0f;
        if (phase_acc_ >= spb) {
            phase_acc_ -= spb;
            // FSK: negative deviation = '1', positive = '0' (standard POCSAG polarity)
            uint8_t bit = (pcm[i] < 0) ? 1 : 0;
            push_bit(bit);
        }
    }
    xSemaphoreGive(lock_);
}

int DecodePocsag::copy_messages(PocsagMessage* out, int max_count) {
    if (!lock_ || !out || max_count <= 0) return 0;
    xSemaphoreTake(lock_, portMAX_DELAY);
    int n = (ring_count_ < max_count) ? ring_count_ : max_count;
    for (int i = 0; i < n; ++i) {
        int idx = (ring_head_ - 1 - i + kMaxMessages * 4) % kMaxMessages;
        out[i] = ring_[idx];
    }
    xSemaphoreGive(lock_);
    return n;
}
