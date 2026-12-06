#pragma once

#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/i2s_std.h"
#include <cstdint>

namespace p4_pins {

// =============================================================================
// LilyGO T-Display-P4 V1.0 AMOLED 4.1" + Keyboard Expansion Verified Pin Map
// Source: Xinyuan-LilyGO/lilygo_device_driver (t_display_p4/v1/config.h &
//         keyboard_expansion_config.h)
// =============================================================================

// --- Main Board I2C Buses ---
// Port 1 (LP_I2C_NUM_0): XL9535 expander, BQ27220 fuel gauge, PCF8563 RTC, GT9895 touch
inline constexpr i2c_port_num_t kI2cMainPort = LP_I2C_NUM_0;
inline constexpr int kI2cMainSda = 7;
inline constexpr int kI2cMainScl = 8;

// Port 2 (I2C_NUM_1): SGM38121 camera LDOs, ES8311 audio codec, AW86224 haptics, IMU
inline constexpr i2c_port_num_t kI2cAuxPort = I2C_NUM_1;
inline constexpr int kI2cAuxSda = 20;
inline constexpr int kI2cAuxScl = 21;

// Port 3 (I2C_NUM_0): Keyboard Expansion XL9555 expander + TCA8418 keyboard controller
inline constexpr i2c_port_num_t kI2cKbdPort = I2C_NUM_0;
inline constexpr int kI2cKbdSda = 46;
inline constexpr int kI2cKbdScl = 45;

// --- I2C Device Addresses ---
inline constexpr uint8_t kAddrXl9535Host = 0x20;
inline constexpr uint8_t kAddrBq27220    = 0x55;
inline constexpr uint8_t kAddrPcf8563    = 0x51;
inline constexpr uint8_t kAddrGt9895     = 0x5D;
inline constexpr uint8_t kAddrSgm38121   = 0x28;
inline constexpr uint8_t kAddrEs8311     = 0x18;
inline constexpr uint8_t kAddrXl9555Kbd  = 0x20;
inline constexpr uint8_t kAddrTca8418    = 0x34;

// --- Host XL9535 Expander Pins (0..7 = Port0 IO0..IO7, 8..15 = Port1 IO10..IO17) ---
inline constexpr int kXl9535IntGpio      = 5;
inline constexpr uint8_t kXlPowerEn3v3   = 0;   // Active LOW: MUST stay 0 on V1.0
inline constexpr uint8_t kXlSky13453Vctl = 1;   // RF antenna switch control
inline constexpr uint8_t kXlScreenRst    = 2;   // RM69A10 reset (active LOW)
inline constexpr uint8_t kXlTouchRst     = 3;   // GT9895 reset (active LOW)
inline constexpr uint8_t kXlTouchInt     = 4;   // GT9895 IRQ (input)
inline constexpr uint8_t kXlEthernetRst  = 5;   // IP101GRI reset (hold 0 = OFF)
inline constexpr uint8_t kXlAudioPowerEn = 6;   // ES8311 + NS4150B amp power (1 = ON, 0 = OFF)
inline constexpr uint8_t kXlIcmInt       = 7;   // IMU IRQ (input)
inline constexpr uint8_t kXlUsbPhyPwrEn  = 8;   // IO10: Keep 1 (disabling leaks ~20 mA on P4)
inline constexpr uint8_t kXlGpsWakeUp    = 9;   // IO11: Keep 0 (GPS OFF)
inline constexpr uint8_t kXlRtcInt       = 10;  // IO12: RTC IRQ (input)
inline constexpr uint8_t kXlC6WakeUp     = 11;  // IO13: ESP32-C6 wakeup (input)
inline constexpr uint8_t kXlEsp32c6En    = 12;  // IO14: ESP32-C6 EN (KEEP 0 = HARD OFF!)
inline constexpr uint8_t kXlSdPowerEn    = 13;  // IO15: Active LOW (1 = OFF, 0 = ON)
inline constexpr uint8_t kXlRadioRst     = 14;  // IO16: Onboard SX1262 / LR2021 reset
inline constexpr uint8_t kXlRadioDio1    = 15;  // IO17: Onboard SX1262 / LR2021 IRQ (input)

// --- Keyboard XL9555 Expander Pins ---
inline constexpr uint8_t kKbdXlTMixRfEn      = 0; // Power gate for CC1101 / nRF24 / ST25R3916
inline constexpr uint8_t kKbdXlCc1101Sw0     = 1; // CC1101 RF band switch bit 0
inline constexpr uint8_t kKbdXlCc1101Sw1     = 2; // CC1101 RF band switch bit 1
inline constexpr uint8_t kKbdXlLed1          = 3; // Status LED 1 (keep OFF)
inline constexpr uint8_t kKbdXlLed2          = 4; // Status LED 2 (keep OFF)
inline constexpr uint8_t kKbdXlLed3          = 5; // Status LED 3 (keep OFF)
inline constexpr uint8_t kKbdXlTca8418Rst    = 6; // TCA8418 reset (active LOW)

// --- Keyboard Backlight & IRQ ---
inline constexpr int kKbdBacklightPwmGpio = 47;   // SY7200A EN (20 kHz PWM, 0% default)
inline constexpr int kKbdTca8418IntGpio   = 48;

// --- Shared Radio SPI Bus (SPI2_HOST) ---
inline constexpr spi_host_device_t kRadioSpiHost = SPI2_HOST;
inline constexpr int kSpiSclk = 2;
inline constexpr int kSpiMosi = 3;
inline constexpr int kSpiMiso = 4;

// Onboard LoRa (SX1262 or LR2021)
inline constexpr int kLoraCs   = 24;
inline constexpr int kLoraBusy = 6;

// Keyboard T-MixRF CC1101 Sub-GHz
inline constexpr int kCc1101Cs   = 36;
inline constexpr int kCc1101Gdo0 = 25;
inline constexpr int kCc1101Gdo2 = 33;

// Keyboard T-MixRF nRF24L01 2.4 GHz
inline constexpr int kNrf24Cs  = 54;
inline constexpr int kNrf24Ce  = 53;
inline constexpr int kNrf24Int = 32;

// Keyboard T-MixRF ST25R3916 NFC (kept deselected/unpowered)
inline constexpr int kSt25Cs   = 27;

// --- Audio I2S (ES8311 + NS4150B) ---
inline constexpr i2s_port_t kAudioI2sPort = I2S_NUM_0;
inline constexpr int kAudioMclk = 13;
inline constexpr int kAudioBclk = 12;
inline constexpr int kAudioWs   = 9;
inline constexpr int kAudioDout = 10;
inline constexpr int kAudioDin  = 11;

// --- MicroSD (SDMMC 4-bit) ---
inline constexpr int kSdClk = 43;
inline constexpr int kSdCmd = 44;
inline constexpr int kSdD0  = 39;
inline constexpr int kSdD1  = 40;
inline constexpr int kSdD2  = 41;
inline constexpr int kSdD3  = 42;

// --- Boot Button ---
inline constexpr int kBootButtonGpio = 35;

// --- RM69A10 4.1" AMOLED Display Parameters ---
inline constexpr int kDisplayWidth         = 568;
inline constexpr int kDisplayHeight        = 1232;
inline constexpr int kDisplayDsiLanes      = 2;
inline constexpr int kDisplayLaneMbps      = 1000;
inline constexpr int kDisplayDpiClkMhz     = 48;
inline constexpr int kDisplayHsync         = 50;
inline constexpr int kDisplayHbp           = 150;
inline constexpr int kDisplayHfp           = 50;
inline constexpr int kDisplayVsync         = 40;
inline constexpr int kDisplayVbp           = 120;
inline constexpr int kDisplayVfp           = 80;

// --- GT9895 Raw Touch Coordinate Space ---
inline constexpr int kTouchRawWidth  = 1060;
inline constexpr int kTouchRawHeight = 2400;

}  // namespace p4_pins
