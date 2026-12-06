#pragma once

#include "board/es8311_audio.h"
#include "board/gt9895_touch.h"
#include "board/rm69a10_display.h"
#include "board/sd_storage.h"
#include "board/tca8418_kbd.h"
#include "dsp/decode_adsb.h"
#include "dsp/decode_p25.h"
#include "dsp/decode_pocsag.h"
#include "dsp/demod_analog.h"
#include "dsp/fft_waterfall.h"
#include "dsp/subghz_capture.h"
#include "power/power_governor.h"
#include "radio/radio_arbiter.h"
#include <cstdint>

enum class UiMode : uint8_t {
    kSpectrum = 0,  // Live FFT + Waterfall + Analog Audio (WFM/NFM/AM)
    kAdsb     = 1,  // 1090 MHz Aircraft Table
    kDigital  = 2,  // POCSAG Pager & P25 Phase 1 C4FM Frame Log
    kSubGhz   = 3,  // Sub-GHz Scanner + Flipper .sub Capture
    kPower    = 4,  // BQ27220 Power Profiler & Rail Status
};

struct UiContext {
    Rm69a10Display* display = nullptr;
    Gt9895Touch* touch = nullptr;
    Tca8418Keyboard* keyboard = nullptr;
    Es8311Audio* audio = nullptr;
    SdStorage* sd = nullptr;
    PowerGovernor* power = nullptr;
    RadioArbiter* arbiter = nullptr;
    FftWaterfall* fft = nullptr;
    DemodAnalog* demod = nullptr;
    DecodeAdsb* adsb = nullptr;
    DecodePocsag* pocsag = nullptr;
    DecodeP25* p25 = nullptr;
    SubGhzCapture* subghz = nullptr;
    RadioDataCallback rx_dispatch_cb;
};

// True-black AMOLED SDR UI optimized for minimum pixel current on battery.
class UiApp {
public:
    void init(const UiContext& ctx);
    void poll_inputs();
    void render_frame();

    UiMode mode() const { return mode_; }
    bool digital_is_p25() const { return digital_is_p25_; }

private:
    struct ButtonRect {
        int x, y, w, h;
        bool hit(int px, int py) const {
            return px >= x && px < (x + w) && py >= y && py < (y + h);
        }
    };

    void handle_key(const KeyEvent& ev);
    void handle_touch(int x, int y);
    void switch_radio(RadioId id);
    void tune_by_steps(int delta_steps);
    void toggle_audio();
    void cycle_brightness();
    void cycle_kbd_backlight();
    void trigger_subghz_capture();

    void draw_header();
    void draw_radio_bar();
    void draw_mode_tabs();
    void draw_spectrum_view();
    void draw_adsb_view();
    void draw_digital_view();
    void draw_subghz_view();
    void draw_power_view();
    void draw_footer();

    UiContext ctx_;
    UiMode mode_ = UiMode::kSpectrum;
    bool digital_is_p25_ = false;
    uint32_t tune_step_hz_ = 100000;  // 100 kHz default
    bool touch_was_down_ = false;
    char toast_[96] = "Booted in Standby (All Radios OFF). Pick a radio above.";

    float spec_buf_[FftWaterfall::kBins] = {};
    uint16_t wf_row_buf_[FftWaterfall::kBins] = {};
};
