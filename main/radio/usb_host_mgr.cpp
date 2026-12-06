#include "radio/usb_host_mgr.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace {
constexpr const char* TAG = "usb_host_mgr";

bool g_installed = false;
TaskHandle_t g_daemon_task = nullptr;

void daemon_task_fn(void* arg) {
    (void)arg;
    while (true) {
        uint32_t event_flags = 0;
        esp_err_t err = usb_host_lib_handle_events(pdMS_TO_TICKS(100), &event_flags);
        if (err == ESP_OK) {
            if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
                usb_host_device_free_all();
            }
        }
    }
}
}  // namespace

bool UsbHostMgr::is_installed() {
    return g_installed;
}

esp_err_t UsbHostMgr::ensure_installed() {
    if (g_installed) return ESP_OK;

    usb_host_config_t host_cfg = {};
    host_cfg.skip_phy_setup = false;
    host_cfg.intr_flags = ESP_INTR_FLAG_LEVEL1;
    esp_err_t err = usb_host_install(&host_cfg);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "usb_host_install failed: %s", esp_err_to_name(err));
        return err;
    }

    if (!g_daemon_task) {
        xTaskCreatePinnedToCore(daemon_task_fn, "usb_host_d", 4096, nullptr, 5, &g_daemon_task, 1);
    }
    g_installed = true;
    ESP_LOGI(TAG, "USB Host singleton daemon online (HS OTG)");
    return ESP_OK;
}
