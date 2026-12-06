# Power Engineering Notes — LilyGO T-Display-P4 AMOLED 4.1" + Keyboard

## 1. Verified V1.0 Power Tree Quirks

1. **XL9535 Preload-Before-Direction**: After power-on, XL9535 output registers default to `0xFF`. Always write safe levels (`POWER_EN_3V3 = 0`, `ESP32C6_EN = 0`, `AUDIO_POWER_EN = 0`, `ETHERNET_RST = 0`, `SD_POWER_EN = 1`) **before** setting pins to output mode.
2. **Keep `POWER_EN_3V3` (IO0) = `0` (active LOW)** on V1.0; toggling it can lock ESP32-P4 into download mode.
3. **Keep `USB_PHY_POWER_EN` (IO10) = `1`**: Per LilyGO's official V1.0 driver, disabling USB PHY power actually causes ~20 mA of leakage current on ESP32-P4.
4. **Never power-on ESP32-C6 unnecessarily**: Enabling C6 via `XL9535 IO14` produces sharp SDIO/RF inrush spikes (`Issue #39`). This firmware keeps `IO14 = 0` permanently.
5. **USB-A VBUS on V1.0 Battery (`Issue #31`)**:
   - The V1.0 board has no internal 5 V boost converter feeding the USB-A port (`U19 TPS2051C` is fed only from `VCC_5V` coming from USB-C).
   - Running strictly on the internal LiPo or docked keyboard 21700 cells powers the P4, AMOLED, Keyboard, Onboard LoRa (`SX1262`/`LR2021`), and Keyboard `T-MixRF` (`CC1101`/`nRF24`) natively, **but does not supply 5 V to the USB-A port**.
   - **Warning**: Plugging a short cable from the Keyboard battery board's 5 V OUT into the P4's USB-C causes a power-cycling boot loop because the P4's `LGS4056H` charger attempts to draw 500 mA from the same boost converter powering the system.
   - To use an external USB RTL-SDR or HackRF on V1.0, feed 5 V into the P4's own Type-C port from a power bank or wall supply (or use V2.0 hardware with the AXP517 PMU).
6. **Hard Power Cycle vs `RST` Button**: Pressing `RST` only resets the ESP32-P4, leaving the `XL9535` expander latched. Our `PowerGovernor` runs `verify_and_heal()` at 2 Hz to detect expander drift and re-apply panel DCS commands automatically.

## 2. Estimated Battery Current Budget

| State | Approx. Draw | Notes |
|---|---|---|
| Standby (`RADIO_OFF`, AMOLED 35%, true-black UI) | ~95–130 mA | C6/Cam/Eth/GPS/Audio/SD/T-MixRF all OFF |
| Onboard `SX1262` DC-DC RX sweep | ~110–145 mA | DC-DC mode cuts SX1262 RX current in half |
| Keyboard `CC1101` Sub-GHz sweep | ~120–155 mA | `T_MIX_RF_EN` gated ON only when active |
| Keyboard `nRF24L01+` 2.4 GHz sweep | ~115–150 mA | 126-channel RPD sweep |
| Audio Amp unmuted (`ES8311` + `NS4150B` @ 55%) | +45–90 mA | Power-gated OFF (`XL9535 IO6 = 0`) when muted |
| USB `RTL-SDR` (`1.024 Msps`, Bias-T OFF) | +260–310 mA | Requires 5 V VBUS on V1.0 |
| USB `HackRF One` (`2 Msps`, Amp & Bias-T OFF) | +330–380 mA | Amp & Bias-T disabled saves ~80 mA |
