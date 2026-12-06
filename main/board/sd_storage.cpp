#include "board/sd_storage.h"
#include "board/p4_pins.h"
#include "driver/sdmmc_host.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>
#include <sys/stat.h>

namespace {
constexpr const char* TAG = "sd_storage";
constexpr const char* kMountPoint = "/sdcard";
}  // namespace

SdStorage::~SdStorage() {
    unmount_and_power_off();
}

void SdStorage::attach(Xl95x5* host_expander) {
    expander_ = host_expander;
    if (expander_ && expander_->is_ready()) {
        // Active LOW: 1 = OFF
        expander_->config_output(p4_pins::kXlSdPowerEn, true);
    }
}

esp_err_t SdStorage::mount() {
    if (card_) return ESP_OK;
    if (!expander_ || !expander_->is_ready()) return ESP_ERR_INVALID_STATE;

    // Power ON SD card (active LOW) and allow smooth rail stabilization
    expander_->write_pin(p4_pins::kXlSdPowerEn, false);
    vTaskDelay(pdMS_TO_TICKS(60));

    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {};
    mount_cfg.format_if_mount_failed = false;
    mount_cfg.max_files = 4;
    mount_cfg.allocation_unit_size = 16 * 1024;

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    // Lower clock (20 MHz instead of 52 MHz) reduces SD peak draw on battery!
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 4;
    slot.clk = static_cast<gpio_num_t>(p4_pins::kSdClk);
    slot.cmd = static_cast<gpio_num_t>(p4_pins::kSdCmd);
    slot.d0  = static_cast<gpio_num_t>(p4_pins::kSdD0);
    slot.d1  = static_cast<gpio_num_t>(p4_pins::kSdD1);
    slot.d2  = static_cast<gpio_num_t>(p4_pins::kSdD2);
    slot.d3  = static_cast<gpio_num_t>(p4_pins::kSdD3);
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    esp_err_t err = esp_vfs_fat_sdmmc_mount(kMountPoint, &host, &slot, &mount_cfg, &card_);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD mount failed (%s) — powering SD rail back OFF", esp_err_to_name(err));
        card_ = nullptr;
        expander_->write_pin(p4_pins::kXlSdPowerEn, true);
        return err;
    }

    ESP_LOGI(TAG, "SD card mounted at %s (20 MHz low-power mode)", kMountPoint);
    return ESP_OK;
}

void SdStorage::unmount_and_power_off() {
    if (card_) {
        esp_vfs_fat_sdcard_unmount(kMountPoint, card_);
        card_ = nullptr;
    }
    if (expander_ && expander_->is_ready()) {
        expander_->write_pin(p4_pins::kXlSdPowerEn, true);
    }
}

esp_err_t SdStorage::write_file_oneshot(const char* rel_path, const uint8_t* data, size_t len) {
    if (!rel_path || !data || len == 0) return ESP_ERR_INVALID_ARG;
    esp_err_t err = mount();
    if (err != ESP_OK) return err;

    mkdir("/sdcard/sdr_lp", 0755);

    char full[192];
    snprintf(full, sizeof(full), "%s/%s", kMountPoint, rel_path);
    FILE* f = fopen(full, "wb");
    if (!f) {
        unmount_and_power_off();
        return ESP_FAIL;
    }
    size_t wrote = fwrite(data, 1, len, f);
    fflush(f);
    fclose(f);
    unmount_and_power_off();
    return (wrote == len) ? ESP_OK : ESP_FAIL;
}
