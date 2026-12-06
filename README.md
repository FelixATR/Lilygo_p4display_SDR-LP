# LilyGO T-Display-P4 Low-Power SDR (`Lilygo_p4display_SDR-LP`)

Battery-first, anti-brownout Software-Defined Radio (SDR) firmware built from scratch in **ESP-IDF v5.5** for the **LilyGO T-Display-P4 AMOLED 4.1"** (`RM69A10`, `568x1232`) + **T-Display-P4 Keyboard** (`TCA8418` + `T-MixRF`).

## Why This Firmware Exists

Feature-packed P4 apps frequently trigger **battery boot loops (`rst:0x1 POWERON`)** by initializing the AMOLED at high brightness, ESP32-C6 Wi-Fi/BLE, audio amplifier, GPS, IMU, SD card, and multiple radios simultaneously.

`Lilygo_p4display_SDR-LP` is architected from the power rails up:

- **Staggered Soft-Start Boot**: Boots at 160 MHz, preloads `XL9535` safe outputs *before* switching pin directions, shuts down unused peripherals with rail-settle delays, brings up the AMOLED at brightness `0` on a true-black frame, and smoothly ramps brightness to `35%`.
- **Hard Power-Gating of Unused Silicon**:
  - `ESP32-C6` (`XL9535 IO14 = 0`): **Hard OFF** (zero Wi-Fi/BLE inrush).
  - `SGM38121` camera LDOs (`AVDD1/DVDD1/AVDD2`): **Forced OFF**.
  - `Ethernet PHY` (`IO5 = 0`) & `GPS` (`IO11 = 0`): **Hard OFF**.
  - `Audio Amp NS4150B + ES8311` (`IO6`): **Power-gated OFF** until user explicitly unmutes (`M`).
  - `MicroSD` (`IO15`, active LOW): **Power-gated OFF** except during one-shot `.sub` file writes.
  - `Keyboard T-MixRF` (`XL9555 IO0`): **Power-gated OFF** unless `CC1101` or `nRF24` is selected.
  - `Keyboard Backlight SY7200A` & `LED1..3`: **0% / OFF** at boot.
  - `USB PHY Power` (`XL9535 IO10 = 1`): Kept `1` per LilyGO V1.0 driver notes (turning it off leaks ~20 mA on ESP32-P4).
- **Strict Single-Active-Radio Arbiter**: Boots in **`RADIO_OFF` (0 RF mA)**. Only **one** radio backend can ever be powered at a time (`OFF`, `Onboard LoRa SX1262/LR2021`, `Keyboard CC1101`, `Keyboard nRF24`, `USB RTL-SDR`, `USB HackRF`). Switching radios always stops, powers down, waits 80 ms, checks `BQ27220` headroom, and then energizes the target radio.
- **3-Tier Live `BQ27220` Brownout Governor**:
  - `NORM (>= 3.50 V)`: Normal configured brightness & sample rates.
  - `ECO (3.35–3.50 V)`: Auto-dims AMOLED, drops UI FPS to 8 Hz, caps CPU & USB SDR sample rate.
  - `SHIELD (< 3.35 V or >260 mV sudden sag)`: Immediately mutes/cuts audio amp and parks the active radio to `OFF` instead of hitting hardware brownout reset.
- **True-Black AMOLED UI**: Pure `#000000` background + noise-floor clipping to black + capped 12 FPS redraws keep lit AMOLED pixels minimal.

## Supported Radios (Exclusive One-at-a-Time Selection)

| Key | Radio | Frequency Range | Battery-Native on V1.0? | Typical RF Draw |
|---|---|---|---|---|
| `Esc` | **OFF (Standby)** | — | Yes | 0 mA |
| `F1` | **Onboard LoRa** (`SX1262` / `LR2021` auto-detect) | 150–960 MHz (2.5 GHz LR2021) | Yes (DC-DC mode) | ~6–12 mA |
| `F2` | **Keyboard CC1101** (`T-MixRF`, auto 315/433/868-915 RF switch) | 300–928 MHz | Yes | ~16 mA |
| `F3` | **Keyboard nRF24L01+** (`T-MixRF` 126-ch 2.4 GHz scanner) | 2.400–2.525 GHz | Yes | ~14 mA |
| `F4` | **USB RTL-SDR** (`RTL2832U + R820T2/R828D`, Bias-T forced OFF) | 24–1766 MHz | Needs 5 V on P4 USB-C* | ~280 mA |
| `F5` | **USB HackRF One** (RX only, Amp & Bias-T forced OFF) | 1 MHz–6 GHz | Needs 5 V on P4 USB-C* | ~350 mA |

> **\*Important T-Display-P4 V1.0 Hardware Note**: On V1.0 boards (`Xinyuan-LilyGO/T-Display-P4` Issue #31), the USB-A host port's 5 V VBUS rail is not boosted from the battery—external 5 V must be supplied to the P4's own USB-C input to power USB SDR dongles. **Do not loop the keyboard battery board's 5 V OUT back into the P4's USB-C** (that causes a hardware charger feedback boot loop). See [docs/POWER_NOTES.md](docs/POWER_NOTES.md) for details.

## Modes & Controls

- **Mode Tabs (`1`–`5` or tap)**:
  - `1:SPEC` — Live 256-bin FFT spectrum + 220-row true-black AMOLED waterfall + WFM/NFM/AM analog audio demod.
  - `2:ADSB` — 1090 MHz Mode-S DF17 aircraft tracker (`T` auto-tunes 1090 MHz @ 2.0 Msps).
  - `3:DIGI` — POCSAG (512/1200/2400 baud) pager decoder & P25 Phase 1 C4FM Frame Sync / NAC / DUID monitor (`D` toggles).
  - `4:SUBG` — Sub-GHz band presets (315 / 433.92 / 868.35 / 915 MHz), OOK pulse preview, and Flipper `.sub` RAW capture to `/sdcard/sdr_lp/` (`R` or `Record` key).
  - `5:PWR` — Live `BQ27220` power profiler (`mV`, `mA`, `mW`, `SoC %`, min voltage, peak draw), rail status matrix, brightness & backlight controls.
- **Shortcuts**: `Left/Right` tune, `Up/Down` RF gain, `S` step size, `D` demod/digital mode, `M` audio mute/power-gate, `B` AMOLED brightness, `K` keyboard backlight, `Esc` emergency `RADIO_OFF`.

## Build & Flash (ESP-IDF v5.5)

```bash
source ~/esp/esp-idf/export.sh
idf.py set-target esp32p4
idf.py build
# Connect right-side USB-C port (P4.U):
idf.py -p /dev/ttyACM0 flash monitor
```

> Use `idf.py menuconfig` → **LilyGO T-Display-P4 Low-Power SDR** to tune default brightness, UI FPS cap, Eco threshold, and Brownout Shield threshold.
