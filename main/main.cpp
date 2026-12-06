#include "board/es8311_audio.h"
#include "board/gt9895_touch.h"
#include "board/p4_pins.h"
#include "board/rm69a10_display.h"
#include "board/sd_storage.h"
#include "board/tca8418_kbd.h"
#include "dsp/decode_adsb.h"
#include "dsp/decode_p25.h"
#include "dsp/decode_pocsag.h"
#include "dsp/demod_analog.h"
#include "dsp/fft_waterfall.h"
#include "dsp/subghz_capture.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "power/power_governor.h"
#include "radio/radio_arbiter.h"
#include "sdkconfig.h"
#include "ui/ui_app.h"

namespace {
constexpr const char* TAG = "sdr_lp";

// Global static instances (avoids large main-task stack frames)
PowerGovernor   g_power;
Rm69a10Display  g_display;
Gt9895Touch     g_touch;
Tca8418Keyboard g_kbd;
Es8311Audio     g_audio;
SdStorage       g_sd;
RadioArbiter    g_arbiter;
FftWaterfall    g_fft;
DemodAnalog     g_demod;
DecodeAdsb      g_adsb;
DecodePocsag    g_pocsag;
DecodeP25       g_p25;
SubGhzCapture   g_subghz;
UiApp           g_ui;

int16_t g_pcm_scratch[1024];

void on_radio_packet(const RadioDataPacket& pkt) {
    // 1. Always feed FFT / Waterfall
    g_fft.push_packet(pkt);

    // 2. Mode-specific DSP on Core 1 (only run the active decoder to save CPU/battery!)
    UiMode mode = g_ui.mode();
    if (mode == UiMode::kAdsb) {
        g_adsb.process(pkt);
        return;
    }

    const bool need_audio = g_audio.is_enabled();
    const bool need_digital = (mode == UiMode::kDigital);
    if ((need_audio || need_digital) &&
        (pkt.format == SampleFormat::kIqU8 || pkt.format == SampleFormat::kIqS8)) {
        if (need_digital && g_demod.mode() != AnalogMod::kNfm) {
            g_demod.set_mode(AnalogMod::kNfm);
        }
        size_t n = g_demod.process(pkt, g_pcm_scratch, sizeof(g_pcm_scratch) / sizeof(g_pcm_scratch[0]), 24000);
        if (n > 0) {
            if (need_audio) {
                g_audio.write_mono_pcm(g_pcm_scratch, n, 15);
            }
            if (need_digital) {
                if (g_ui.digital_is_p25()) {
                    g_p25.process_pcm(g_pcm_scratch, n, 24000);
                } else {
                    g_pocsag.process_pcm(g_pcm_scratch, n, 24000);
                }
            }
        }
    }
}

void power_monitor_task(void* arg) {
    (void)arg;
    while (true) {
        g_power.tick();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void ui_loop_task(void* arg) {
    (void)arg;
    while (true) {
        g_ui.poll_inputs();
        g_ui.render_frame();

        // Cap UI FPS tightly (even lower in Eco / Brownout Shield) to save AMOLED + PSRAM power
        int fps = CONFIG_SDRLP_UI_TARGET_FPS;
        if (g_power.tier() == PowerTier::kEcoThrottle) fps = 8;
        else if (g_power.tier() == PowerTier::kBrownoutShield) fps = 4;
        if (fps < 2) fps = 2;
        vTaskDelay(pdMS_TO_TICKS(1000 / fps));
    }
}
}  // namespace

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "=== LilyGO T-Display-P4 Low-Power SDR (Staggered Boot) ===");

    // Stage 0: NVS (minimal)
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    // Stage 1: Safe I2C + XL9535 rail shutoff (C6/Eth/GPS/Audio/SD/LoRa OFF) + SGM38121 Cam OFF + BQ27220
    g_power.init_buses_and_safe_rails();
    vTaskDelay(pdMS_TO_TICKS(60));

    // Stage 2: Internal ESP32-P4 LDOs (ch3=2.5V MIPI, ch4=3.3V IO)
    g_power.init_internal_ldos();
    vTaskDelay(pdMS_TO_TICKS(40));

    // Stage 3: Probe Keyboard Expansion FIRST so we automatically boot in Landscape when docked!
    bool keyboard_docked = false;
    if (g_power.init_keyboard_expander() == ESP_OK) {
        keyboard_docked = (g_kbd.init(g_power.i2c_kbd(), g_power.kbd_expander()) == ESP_OK);
    }
    DisplayRotation initial_rot = keyboard_docked ? DisplayRotation::kLandscapeCw
                                                  : DisplayRotation::kPortrait;

    // Stage 4: RM69A10 4.1" AMOLED bringup (zero-copy @ 48 MHz DPI, brightness 0 -> smooth ramp)
    g_display.init(g_power.host_expander(), CONFIG_SDRLP_DEFAULT_BRIGHTNESS, initial_rot);
    vTaskDelay(pdMS_TO_TICKS(40));

    // Stage 5: Capacitive Touch (GT9895)
    g_touch.init(g_power.i2c_main(), g_power.host_expander(), p4_pins::kAddrGt9895);

    // Stage 5: Attach power-gated Audio & SD (both remain HARD OFF until user uses them!)
    g_audio.attach(g_power.i2c_aux(), g_power.host_expander());
    g_sd.attach(g_power.host_expander());

    // Stage 6: Init DSP engines & RadioArbiter (boots in RADIO_OFF — 0 RF mA!)
    g_fft.init();
    g_demod.reset();
    g_adsb.init();
    g_pocsag.init();
    g_p25.init();
    g_arbiter.init(&g_power);

    // Bind Brownout Shield callback so any VBAT sag immediately parks the active radio
    g_power.bind_peripherals(&g_display, &g_audio, [](const char* reason) {
        g_arbiter.park_all(reason);
    });

    // Stage 7: Launch Power Monitor & True-Black UI tasks on Core 0
    UiContext uctx = {};
    uctx.display = &g_display;
    uctx.touch = &g_touch;
    uctx.keyboard = &g_kbd;
    uctx.audio = &g_audio;
    uctx.sd = &g_sd;
    uctx.power = &g_power;
    uctx.arbiter = &g_arbiter;
    uctx.fft = &g_fft;
    uctx.demod = &g_demod;
    uctx.adsb = &g_adsb;
    uctx.pocsag = &g_pocsag;
    uctx.p25 = &g_p25;
    uctx.subghz = &g_subghz;
    uctx.rx_dispatch_cb = on_radio_packet;
    g_ui.init(uctx);

    xTaskCreatePinnedToCore(power_monitor_task, "pwr_gov", 4096, nullptr, 6, nullptr, 0);
    xTaskCreatePinnedToCore(ui_loop_task, "ui_loop", 8192, nullptr, 4, nullptr, 0);

    ESP_LOGI(TAG, "Staggered low-power boot complete! Active radio: OFF (0 RF mA).");
}
