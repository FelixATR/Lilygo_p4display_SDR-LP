#include "dsp/decode_adsb.h"
#include "esp_timer.h"
#include <cmath>
#include <cstring>

namespace {
constexpr char kCallsignLut[] =
    "#ABCDEFGHIJKLMNOPQRSTUVWXYZ##### ###############0123456789######";
}  // namespace

bool DecodeAdsb::init() {
    if (!lock_) lock_ = xSemaphoreCreateMutex();
    return lock_ != nullptr;
}

void DecodeAdsb::clear() {
    if (!lock_) return;
    xSemaphoreTake(lock_, portMAX_DELAY);
    for (auto& e : table_) e = AircraftEntry{};
    total_frames_ = 0;
    xSemaphoreGive(lock_);
}

uint32_t DecodeAdsb::modes_crc24(const uint8_t* msg, int bits) {
    constexpr uint32_t kPoly = 0xFFF409U;
    uint32_t crc = 0;
    int bytes = bits / 8;
    for (int i = 0; i < bytes - 3; ++i) {
        crc ^= static_cast<uint32_t>(msg[i]) << 16;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x800000U) {
                crc = ((crc << 1) ^ kPoly) & 0xFFFFFFU;
            } else {
                crc = (crc << 1) & 0xFFFFFFU;
            }
        }
    }
    return crc;
}

AircraftEntry* DecodeAdsb::find_or_alloc(uint32_t icao, int64_t now_ms) {
    int oldest = 0;
    int64_t oldest_ts = INT64_MAX;
    for (int i = 0; i < kMaxAircraft; ++i) {
        if (table_[i].active && table_[i].icao == icao) return &table_[i];
        if (!table_[i].active) {
            table_[i] = AircraftEntry{};
            table_[i].active = true;
            table_[i].icao = icao;
            return &table_[i];
        }
        if (table_[i].last_seen_ms < oldest_ts) {
            oldest_ts = table_[i].last_seen_ms;
            oldest = i;
        }
    }
    table_[oldest] = AircraftEntry{};
    table_[oldest].active = true;
    table_[oldest].icao = icao;
    return &table_[oldest];
}

void DecodeAdsb::decode_df17(const uint8_t* msg) {
    uint8_t df = (msg[0] >> 3) & 0x1F;
    if (df != 17 && df != 18) return;

    uint32_t rx_crc = (static_cast<uint32_t>(msg[11]) << 16) |
                      (static_cast<uint32_t>(msg[12]) << 8) |
                      static_cast<uint32_t>(msg[13]);
    if (modes_crc24(msg, 112) != rx_crc) return;

    uint32_t icao = (static_cast<uint32_t>(msg[1]) << 16) |
                    (static_cast<uint32_t>(msg[2]) << 8) |
                    static_cast<uint32_t>(msg[3]);
    uint8_t tc = (msg[4] >> 3) & 0x1F;
    int64_t now_ms = esp_timer_get_time() / 1000LL;

    xSemaphoreTake(lock_, portMAX_DELAY);
    total_frames_++;
    AircraftEntry* ac = find_or_alloc(icao, now_ms);
    ac->msg_count++;
    ac->last_seen_ms = now_ms;

    if (tc >= 1 && tc <= 4) {
        // Aircraft Identification (8 x 6-bit chars)
        uint8_t chars[8];
        chars[0] = (msg[5] >> 2) & 0x3F;
        chars[1] = ((msg[5] & 0x03) << 4) | ((msg[6] >> 4) & 0x0F);
        chars[2] = ((msg[6] & 0x0F) << 2) | ((msg[7] >> 6) & 0x03);
        chars[3] = msg[7] & 0x3F;
        chars[4] = (msg[8] >> 2) & 0x3F;
        chars[5] = ((msg[8] & 0x03) << 4) | ((msg[9] >> 4) & 0x0F);
        chars[6] = ((msg[9] & 0x0F) << 2) | ((msg[10] >> 6) & 0x03);
        chars[7] = msg[10] & 0x3F;
        for (int i = 0; i < 8; ++i) ac->callsign[i] = kCallsignLut[chars[i] & 0x3F];
        ac->callsign[8] = '\0';
    } else if (tc >= 9 && tc <= 18) {
        // Airborne Position (12-bit altitude)
        uint16_t alt12 = (static_cast<uint16_t>(msg[5]) << 4) | ((msg[6] >> 4) & 0x0F);
        if (alt12 & 0x10) {  // Q-bit = 1 -> 25 ft increments
            int n = ((alt12 & 0x0FE0) >> 1) | (alt12 & 0x000F);
            ac->altitude_ft = n * 25 - 1000;
        }
    } else if (tc == 19) {
        // Airborne Velocity (subtypes 1 & 2)
        uint8_t st = msg[4] & 0x07;
        if (st == 1 || st == 2) {
            int ew_sign = (msg[5] >> 2) & 1;
            int ew_vel = (((msg[5] & 0x03) << 8) | msg[6]) - 1;
            int ns_sign = (msg[7] >> 7) & 1;
            int ns_vel = (((msg[7] & 0x7F) << 3) | ((msg[8] >> 5) & 0x07)) - 1;
            if (ew_vel >= 0 && ns_vel >= 0) {
                float vx = ew_sign ? -static_cast<float>(ew_vel) : static_cast<float>(ew_vel);
                float vy = ns_sign ? -static_cast<float>(ns_vel) : static_cast<float>(ns_vel);
                ac->speed_kt = static_cast<int16_t>(std::sqrtf(vx * vx + vy * vy));
                float hdg = std::atan2f(vx, vy) * (180.0f / 3.14159265f);
                if (hdg < 0) hdg += 360.0f;
                ac->heading_deg = static_cast<int16_t>(hdg);
            }
        }
    }
    xSemaphoreGive(lock_);
}

void DecodeAdsb::process(const RadioDataPacket& pkt) {
    if (!lock_ || !pkt.data || pkt.count < 240) return;
    if (pkt.format != SampleFormat::kIqU8 && pkt.format != SampleFormat::kIqS8) return;
    // ADS-B requires ~2.0 Msps (0.5 us per sample)
    if (pkt.sample_rate_hz < 1800000 || pkt.sample_rate_hz > 2200000) return;

    const bool is_u8 = (pkt.format == SampleFormat::kIqU8);
    const uint8_t* u8 = static_cast<const uint8_t*>(pkt.data);
    const int8_t*  s8 = static_cast<const int8_t*>(pkt.data);

    auto mag_at = [&](size_t idx) -> int32_t {
        int32_t iv = is_u8 ? (static_cast<int32_t>(u8[2 * idx]) - 127) : static_cast<int32_t>(s8[2 * idx]);
        int32_t qv = is_u8 ? (static_cast<int32_t>(u8[2 * idx + 1]) - 127) : static_cast<int32_t>(s8[2 * idx + 1]);
        return iv * iv + qv * qv;
    };

    // Scan for Mode-S 8 us preamble at 2 Msps: pulses at +0, +2, +7, +9; quiet at +1,+3,+4,+5,+6,+8,+10..15
    const size_t limit = pkt.count - 240;
    for (size_t i = 0; i < limit; ++i) {
        int32_t p0 = mag_at(i);
        int32_t p2 = mag_at(i + 2);
        int32_t p7 = mag_at(i + 7);
        int32_t p9 = mag_at(i + 9);
        int32_t high = (p0 + p2 + p7 + p9) >> 2;
        if (high < 400) continue;

        int32_t q1 = mag_at(i + 1);
        int32_t q3 = mag_at(i + 3);
        int32_t q4 = mag_at(i + 4);
        int32_t q5 = mag_at(i + 5);
        int32_t q6 = mag_at(i + 6);
        int32_t q8 = mag_at(i + 8);
        if (!(p0 > q1 && p2 > q1 && p2 > q3 && p7 > q6 && p7 > q8 && p9 > q8)) continue;
        int32_t low = (q3 + q4 + q5 + q6) >> 2;
        if (high < low * 2) continue;

        // Extract 112 PPM bits starting at i + 16 (2 samples per bit)
        uint8_t msg[14] = {};
        for (int b = 0; b < 112; ++b) {
            int32_t a = mag_at(i + 16 + b * 2);
            int32_t c = mag_at(i + 16 + b * 2 + 1);
            if (a > c) msg[b >> 3] |= static_cast<uint8_t>(0x80 >> (b & 7));
        }

        decode_df17(msg);
        i += 224;
    }
}

int DecodeAdsb::copy_aircraft(AircraftEntry* out, int max_count) {
    if (!lock_ || !out || max_count <= 0) return 0;
    int64_t now_ms = esp_timer_get_time() / 1000LL;
    int n = 0;
    xSemaphoreTake(lock_, portMAX_DELAY);
    for (int i = 0; i < kMaxAircraft && n < max_count; ++i) {
        if (!table_[i].active) continue;
        if (now_ms - table_[i].last_seen_ms > 90000LL) {
            table_[i].active = false;
            continue;
        }
        out[n++] = table_[i];
    }
    xSemaphoreGive(lock_);
    return n;
}
