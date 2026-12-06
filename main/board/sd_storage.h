#pragma once

#include "board/xl95x5.h"
#include "esp_err.h"
#include "sdmmc_cmd.h"
#include <cstddef>
#include <cstdint>

// On-demand power-gated SDMMC card storage (/sdcard).
// Keeps XL9535 IO15 (SD_POWER_EN, active LOW) = 1 (OFF) unless actively saving
// Flipper .sub captures or decoded RF logs, saving ~15-40 mA of idle SD current.
class SdStorage {
public:
    ~SdStorage();
    void attach(Xl95x5* host_expander);

    esp_err_t mount();
    void unmount_and_power_off();
    bool is_mounted() const { return card_ != nullptr; }

    // Convenience: mount -> write file -> unmount & cut SD rail
    esp_err_t write_file_oneshot(const char* rel_path, const uint8_t* data, size_t len);

private:
    Xl95x5* expander_ = nullptr;
    sdmmc_card_t* card_ = nullptr;
};
