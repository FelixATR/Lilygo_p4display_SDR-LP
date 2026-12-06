#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "radio/radio_types.h"
#include <cstdint>

struct AircraftEntry {
    bool active = false;
    uint32_t icao = 0;
    char callsign[10] = {};
    int32_t altitude_ft = -1;
    int16_t speed_kt = -1;
    int16_t heading_deg = -1;
    uint32_t msg_count = 0;
    int64_t last_seen_ms = 0;
};

// Lightweight 1090 MHz ADS-B / Mode-S DF17 Decoder (expects 2.0 Msps IQ stream).
class DecodeAdsb {
public:
    static constexpr int kMaxAircraft = 24;

    bool init();
    void clear();
    void process(const RadioDataPacket& pkt);

    int copy_aircraft(AircraftEntry* out, int max_count);
    uint32_t total_frames() const { return total_frames_; }

private:
    static uint32_t modes_crc24(const uint8_t* msg, int bits);
    void decode_df17(const uint8_t* msg);
    AircraftEntry* find_or_alloc(uint32_t icao, int64_t now_ms);

    SemaphoreHandle_t lock_ = nullptr;
    AircraftEntry table_[kMaxAircraft] = {};
    uint32_t total_frames_ = 0;
};
