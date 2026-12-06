#pragma once

#include "esp_err.h"
#include "usb/usb_host.h"

// Shared ESP32-P4 USB Host Daemon singleton.
// Lazily installs USB Host ONCE on first USB SDR selection (F4/F5), and keeps
// a single clean daemon task so switching between RTL-SDR, HackRF, and SPI radios
// can NEVER deadlock on repeated usb_host_install()/usb_host_uninstall() cycles.
class UsbHostMgr {
public:
    static esp_err_t ensure_installed();
    static bool is_installed();
};
