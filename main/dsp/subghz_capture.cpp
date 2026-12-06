#include "dsp/subghz_capture.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include <cstdio>
#include <cstring>

namespace {
constexpr const char* TAG = "subghz_cap";
}

esp_err_t SubGhzCapture::capture_and_save(RadioCc1101* cc1101, SdStorage* sd, uint64_t freq_hz) {
    if (!cc1101 || !cc1101->is_powered()) {
        snprintf(status_, sizeof(status_), "Select CC1101 (F2) before capturing");
        return ESP_ERR_INVALID_STATE;
    }

    size_t count = 0;
    esp_err_t err = cc1101->capture_ook_pulses(freq_hz, pulses_, kMaxPulses, &count, 1000);
    if (err != ESP_OK) {
        snprintf(status_, sizeof(status_), "Capture error (%s)", esp_err_to_name(err));
        return err;
    }
    last_count_ = count;
    if (count < 8) {
        snprintf(status_, sizeof(status_), "No OOK signal seen (%u edges)", static_cast<unsigned>(count));
        return ESP_OK;
    }

    // Format Flipper Zero SubGhz RAW (.sub) in PSRAM buffer
    constexpr size_t kBufSize = 32768;
    char* text = static_cast<char*>(heap_caps_malloc(kBufSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!text) {
        snprintf(status_, sizeof(status_), "Captured %u pulses (OOM for SD)", static_cast<unsigned>(count));
        return ESP_ERR_NO_MEM;
    }

    int pos = snprintf(
        text, kBufSize,
        "Filetype: Flipper SubGhz RAW File\n"
        "Version: 1\n"
        "Frequency: %llu\n"
        "Preset: FuriHalSubGhzPresetOok650Async\n"
        "Protocol: RAW\n",
        static_cast<unsigned long long>(freq_hz));

    for (size_t i = 0; i < count && pos < static_cast<int>(kBufSize - 64); ++i) {
        if ((i % 24) == 0) {
            pos += snprintf(text + pos, kBufSize - pos, "RAW_Data:");
        }
        pos += snprintf(text + pos, kBufSize - pos, " %ld", static_cast<long>(pulses_[i]));
        if ((i % 24) == 23 || i + 1 == count) {
            pos += snprintf(text + pos, kBufSize - pos, "\n");
        }
    }

    if (sd) {
        char rel[64];
        snprintf(rel, sizeof(rel), "sdr_lp/cap_%04lu.sub", static_cast<unsigned long>(file_seq_++));
        err = sd->write_file_oneshot(rel, reinterpret_cast<const uint8_t*>(text), static_cast<size_t>(pos));
        if (err == ESP_OK) {
            snprintf(status_, sizeof(status_), "Saved %u pulses -> /sdcard/%s",
                     static_cast<unsigned>(count), rel);
        } else {
            snprintf(status_, sizeof(status_), "Captured %u pulses (no SD card)", static_cast<unsigned>(count));
        }
    } else {
        snprintf(status_, sizeof(status_), "Captured %u OOK pulses in RAM", static_cast<unsigned>(count));
    }

    heap_caps_free(text);
    ESP_LOGI(TAG, "%s", status_);
    return ESP_OK;
}
