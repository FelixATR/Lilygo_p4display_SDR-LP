#include "ui/ui_app.h"
#include "sdkconfig.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
// AMOLED rounded corner safe insets (panel physical corner radius = 72 px!)
// Top header (y < 60) and bottom footer (y > 508) use kCornerPadX = 80 px on left & right.
// Middle band (straight glass edges) uses kPadX = 24 px.
constexpr int kCornerPadX = 80;
constexpr int kPadX       = 24;

// Landscape geometry (1232 x 568)
constexpr int kLW = 1232;
constexpr int kLH = 568;
constexpr int kLHeaderH = 48;
constexpr int kLBarY    = 52;
constexpr int kLBarH    = 44;
constexpr int kLBodyY   = 100;
constexpr int kLFooterY = 520;

// Portrait geometry (568 x 1232)
constexpr int kPW = 568;
constexpr int kPHeaderH   = 68;
constexpr int kPRadioBarY = 72;
constexpr int kPRadioBarH = 64;
constexpr int kPModeTabY  = 142;
constexpr int kPModeTabH  = 56;
constexpr int kPBodyY     = 206;
constexpr int kPFooterY   = 1168;

constexpr RadioId kRadioOrder[6] = {
    RadioId::kOff,
    RadioId::kOnboardLora,
    RadioId::kKbdCc1101,
    RadioId::kKbdNrf24,
    RadioId::kUsbRtlSdr,
    RadioId::kUsbHackRf,
};

constexpr const char* kModeNames[5] = {
    "1:SPEC", "2:ADSB", "3:DIGI", "4:SUBG", "5:PWR"
};

void format_freq_mhz(uint64_t hz, char* buf, size_t len) {
    uint64_t mhz = hz / 1000000ULL;
    uint64_t khz = (hz % 1000000ULL) / 1000ULL;
    uint64_t rem = hz % 1000ULL;
    snprintf(buf, len, "%llu.%03llu.%03llu MHz",
             static_cast<unsigned long long>(mhz),
             static_cast<unsigned long long>(khz),
             static_cast<unsigned long long>(rem));
}
}  // namespace

void UiApp::init(const UiContext& ctx) {
    ctx_ = ctx;
}

void UiApp::switch_radio(RadioId id) {
    if (!ctx_.arbiter) return;
    if (ctx_.fft) ctx_.fft->clear();
    esp_err_t err = ctx_.arbiter->select_radio(id, ctx_.rx_dispatch_cb);
    snprintf(toast_, sizeof(toast_), "%s", ctx_.arbiter->status_message());
    if (err != ESP_OK && ctx_.audio && ctx_.audio->is_enabled()) {
        ctx_.audio->disable();
    }
}

void UiApp::tune_by_steps(int delta_steps) {
    if (!ctx_.arbiter) return;
    int64_t cur = static_cast<int64_t>(ctx_.arbiter->frequency_hz());
    int64_t next = cur + static_cast<int64_t>(delta_steps) * static_cast<int64_t>(tune_step_hz_);
    if (next < 1000000LL) next = 1000000LL;
    ctx_.arbiter->set_frequency(static_cast<uint64_t>(next));
    char fbuf[32];
    format_freq_mhz(ctx_.arbiter->frequency_hz(), fbuf, sizeof(fbuf));
    snprintf(toast_, sizeof(toast_), "Tuned %s (step %lu kHz)",
             fbuf, static_cast<unsigned long>(tune_step_hz_ / 1000));
}

void UiApp::toggle_audio() {
    if (!ctx_.audio) return;
    if (ctx_.audio->is_enabled()) {
        ctx_.audio->disable();
        snprintf(toast_, sizeof(toast_), "Audio MUTED (amp rail power-gated OFF)");
    } else {
        if (ctx_.power && ctx_.power->tier() == PowerTier::kBrownoutShield) {
            snprintf(toast_, sizeof(toast_), "Audio blocked: Brownout Shield active");
            return;
        }
        if (ctx_.audio->enable(24000, 55) == ESP_OK) {
            snprintf(toast_, sizeof(toast_), "Audio ON (24 kHz, vol 55%%)");
        } else {
            snprintf(toast_, sizeof(toast_), "Audio init failed (ES8311)");
        }
    }
}

void UiApp::cycle_brightness() {
    if (!ctx_.display) return;
    uint8_t cur = ctx_.display->brightness();
    uint8_t next = (cur < 55) ? 90 : (cur < 130 ? 150 : 40);
    ctx_.display->set_brightness(next);
    snprintf(toast_, sizeof(toast_), "AMOLED brightness: %u%%",
             static_cast<unsigned>((next * 100U) / 255U));
}

void UiApp::cycle_kbd_backlight() {
    if (!ctx_.keyboard || !ctx_.keyboard->is_ready()) {
        snprintf(toast_, sizeof(toast_), "Keyboard not detected");
        return;
    }
    uint8_t cur = ctx_.keyboard->backlight_percent();
    uint8_t next = (cur == 0) ? 15 : (cur < 25 ? 30 : 0);
    ctx_.keyboard->set_backlight_percent(next);
    snprintf(toast_, sizeof(toast_), "Keyboard backlight: %u%%", next);
}

void UiApp::cycle_rotation() {
    if (!ctx_.display) return;
    DisplayRotation r = ctx_.display->rotation();
    DisplayRotation nr = (r == DisplayRotation::kLandscapeCw) ? DisplayRotation::kLandscapeCcw :
                         (r == DisplayRotation::kLandscapeCcw) ? DisplayRotation::kPortrait :
                         DisplayRotation::kLandscapeCw;
    ctx_.display->set_rotation(nr);
    const char* name = (nr == DisplayRotation::kLandscapeCw) ? "Landscape CW" :
                       (nr == DisplayRotation::kLandscapeCcw) ? "Landscape CCW" : "Portrait";
    snprintf(toast_, sizeof(toast_), "Orientation: %s", name);
}

void UiApp::trigger_subghz_capture() {
    if (!ctx_.subghz || !ctx_.arbiter) return;
    snprintf(toast_, sizeof(toast_), "Capturing 1.0s OOK on CC1101...");
    render_frame();
    ctx_.subghz->capture_and_save(ctx_.arbiter->cc1101(), ctx_.sd, ctx_.arbiter->frequency_hz());
    snprintf(toast_, sizeof(toast_), "%s", ctx_.subghz->last_status());
}

void UiApp::handle_key(const KeyEvent& ev) {
    if (!ev.valid || !ev.pressed) return;

    switch (ev.code) {
        case KeyCode::kEsc:
            switch_radio(RadioId::kOff);
            if (ctx_.audio && ctx_.audio->is_enabled()) ctx_.audio->disable();
            return;
        case KeyCode::kF1: switch_radio(RadioId::kOnboardLora); return;
        case KeyCode::kF2: switch_radio(RadioId::kKbdCc1101);   return;
        case KeyCode::kF3: switch_radio(RadioId::kKbdNrf24);    return;
        case KeyCode::kF4: switch_radio(RadioId::kUsbRtlSdr);   return;
        case KeyCode::kF5: switch_radio(RadioId::kUsbHackRf);   return;
        case KeyCode::kF11: cycle_rotation(); return;
        case KeyCode::kLeft:  tune_by_steps(-1); return;
        case KeyCode::kRight: tune_by_steps(+1); return;
        case KeyCode::kUp:
            if (ctx_.arbiter) ctx_.arbiter->set_gain_db(ctx_.arbiter->gain_db() + 4);
            snprintf(toast_, sizeof(toast_), "RF Gain: %d dB", ctx_.arbiter ? ctx_.arbiter->gain_db() : 0);
            return;
        case KeyCode::kDown:
            if (ctx_.arbiter) ctx_.arbiter->set_gain_db(ctx_.arbiter->gain_db() - 4);
            snprintf(toast_, sizeof(toast_), "RF Gain: %d dB", ctx_.arbiter ? ctx_.arbiter->gain_db() : 0);
            return;
        case KeyCode::kRecord:
            trigger_subghz_capture();
            return;
        default: break;
    }

    switch (ev.ascii) {
        case '1': mode_ = UiMode::kSpectrum; break;
        case '2': mode_ = UiMode::kAdsb;     break;
        case '3': mode_ = UiMode::kDigital;  break;
        case '4': mode_ = UiMode::kSubGhz;   break;
        case '5': mode_ = UiMode::kPower;    break;
        case 'm': case 'M': toggle_audio(); break;
        case 'b': case 'B': cycle_brightness(); break;
        case 'k': case 'K': cycle_kbd_backlight(); break;
        case 'o': case 'O': cycle_rotation(); break;
        case 'r': case 'R': trigger_subghz_capture(); break;
        case 's': case 'S':
            tune_step_hz_ = (tune_step_hz_ == 1000) ? 10000 :
                            (tune_step_hz_ == 10000) ? 100000 :
                            (tune_step_hz_ == 100000) ? 1000000 : 1000;
            snprintf(toast_, sizeof(toast_), "Tune step: %lu kHz", static_cast<unsigned long>(tune_step_hz_ / 1000));
            break;
        case 'd': case 'D':
            if (mode_ == UiMode::kDigital) {
                digital_is_p25_ = !digital_is_p25_;
                snprintf(toast_, sizeof(toast_), "Digital decoder: %s", digital_is_p25_ ? "P25 C4FM" : "POCSAG");
            } else if (ctx_.demod) {
                AnalogMod m = ctx_.demod->mode();
                AnalogMod nm = (m == AnalogMod::kWfm) ? AnalogMod::kNfm :
                               (m == AnalogMod::kNfm) ? AnalogMod::kAm : AnalogMod::kWfm;
                ctx_.demod->set_mode(nm);
                snprintf(toast_, sizeof(toast_), "Demod: %s", DemodAnalog::mode_name(nm));
            }
            break;
        case 't': case 'T':
            if (mode_ == UiMode::kAdsb && ctx_.arbiter) {
                ctx_.arbiter->set_sample_rate(2000000);
                ctx_.arbiter->set_frequency(1090000000ULL);
                snprintf(toast_, sizeof(toast_), "Tuned 1090 MHz @ 2.0 Msps for ADS-B");
            }
            break;
        case 'p': case 'P':
            if (ctx_.power) ctx_.power->clear_shield_if_recovered();
            mode_ = UiMode::kPower;
            break;
        default: break;
    }
}

void UiApp::handle_touch(int lx, int ly) {
    if (ctx_.display && ctx_.display->is_landscape()) {
        handle_touch_landscape(lx, ly);
    } else {
        handle_touch_portrait(lx, ly);
    }
}

void UiApp::handle_touch_landscape(int x, int y) {
    // Top bar ROT button inset inside the top-right rounded corner
    if (y < kLHeaderH && x >= kLW - kCornerPadX - 110 && x <= kLW - kCornerPadX) {
        cycle_rotation();
        return;
    }

    // Combined Radio + Mode strip (y = 48..92)
    if (y >= kLBarY && y < kLBarY + kLBarH) {
        if (x >= kPadX && x < 670) {
            int idx = std::clamp(((x - kPadX) * 6) / (670 - kPadX), 0, 5);
            switch_radio(kRadioOrder[idx]);
            return;
        }
        if (x >= 686 && x < kLW - kPadX) {
            int idx = std::clamp(((x - 686) * 5) / (kLW - kPadX - 686), 0, 4);
            mode_ = static_cast<UiMode>(idx);
            return;
        }
    }

    // Right-hand control sidebar (x = 918..1204)
    if (x >= 918 && x <= kLW - kPadX) {
        if (mode_ == UiMode::kSpectrum) {
            bool left_col = (x < 1060);
            if (y >= 254 && y < 314) {
                if (left_col) tune_by_steps(-1);
                else          tune_by_steps(+1);
            } else if (y >= 318 && y < 378) {
                if (left_col) {
                    tune_step_hz_ = (tune_step_hz_ == 10000) ? 100000 :
                                    (tune_step_hz_ == 100000) ? 1000000 : 10000;
                    snprintf(toast_, sizeof(toast_), "Step: %lu kHz", static_cast<unsigned long>(tune_step_hz_ / 1000));
                } else {
                    toggle_audio();
                }
            } else if (y >= 382 && y < 442) {
                if (left_col && ctx_.demod) {
                    AnalogMod m = ctx_.demod->mode();
                    ctx_.demod->set_mode(m == AnalogMod::kWfm ? AnalogMod::kNfm :
                                         (m == AnalogMod::kNfm ? AnalogMod::kAm : AnalogMod::kWfm));
                } else {
                    cycle_brightness();
                }
            } else if (y >= 446 && y < 508 && ctx_.arbiter) {
                ctx_.arbiter->set_gain_db(left_col ? std::max(0, ctx_.arbiter->gain_db() - 4)
                                                   : std::min(49, ctx_.arbiter->gain_db() + 4));
            }
        } else if (mode_ == UiMode::kAdsb) {
            if (y >= 160 && y < 240 && ctx_.arbiter) {
                ctx_.arbiter->set_sample_rate(2000000);
                ctx_.arbiter->set_frequency(1090000000ULL);
                snprintf(toast_, sizeof(toast_), "Tuned 1090 MHz @ 2.0 Msps");
            } else if (y >= 260 && y < 340 && ctx_.adsb) {
                ctx_.adsb->clear();
                snprintf(toast_, sizeof(toast_), "Aircraft table cleared");
            }
        } else if (mode_ == UiMode::kDigital) {
            if (y >= 160 && y < 240) {
                digital_is_p25_ = !digital_is_p25_;
            } else if (y >= 260 && y < 340 && ctx_.pocsag) {
                uint16_t b = ctx_.pocsag->baud();
                ctx_.pocsag->set_baud(b == 512 ? 1200 : (b == 1200 ? 2400 : 512));
            }
        } else if (mode_ == UiMode::kSubGhz) {
            const uint64_t presets[4] = {315000000ULL, 433920000ULL, 868350000ULL, 915000000ULL};
            if (y >= 170 && y < 380 && ctx_.arbiter) {
                int row = std::clamp((y - 170) / 52, 0, 3);
                ctx_.arbiter->set_frequency(presets[row]);
            } else if (y >= 400 && y < 500) {
                trigger_subghz_capture();
            }
        } else if (mode_ == UiMode::kPower) {
            if (y >= 160 && y < 230) cycle_brightness();
            else if (y >= 245 && y < 315) cycle_kbd_backlight();
            else if (y >= 330 && y < 400) cycle_rotation();
            else if (y >= 415 && y < 485 && ctx_.power) ctx_.power->clear_shield_if_recovered();
        }
    }
}

void UiApp::handle_touch_portrait(int x, int y) {
    if (y >= kPRadioBarY && y < kPRadioBarY + kPRadioBarH) {
        int idx = std::clamp((x * 6) / kPW, 0, 5);
        switch_radio(kRadioOrder[idx]);
        return;
    }
    if (y >= kPModeTabY && y < kPModeTabY + kPModeTabH) {
        int idx = std::clamp((x * 5) / kPW, 0, 4);
        mode_ = static_cast<UiMode>(idx);
        return;
    }
    if (mode_ == UiMode::kSpectrum && y >= 990 && y <= 1140) {
        int col = std::clamp((x * 4) / kPW, 0, 3);
        int row = (y < 1065) ? 0 : 1;
        if (row == 0) {
            if (col == 0) tune_by_steps(-1);
            else if (col == 1) tune_by_steps(+1);
            else if (col == 2) {
                tune_step_hz_ = (tune_step_hz_ == 10000) ? 100000 :
                                (tune_step_hz_ == 100000) ? 1000000 : 10000;
            } else toggle_audio();
        } else {
            if (col == 0 && ctx_.demod) {
                AnalogMod m = ctx_.demod->mode();
                ctx_.demod->set_mode(m == AnalogMod::kWfm ? AnalogMod::kNfm :
                                     (m == AnalogMod::kNfm ? AnalogMod::kAm : AnalogMod::kWfm));
            } else if (col == 1 && ctx_.arbiter) {
                ctx_.arbiter->set_gain_db(std::max(0, ctx_.arbiter->gain_db() - 4));
            } else if (col == 2 && ctx_.arbiter) {
                ctx_.arbiter->set_gain_db(std::min(49, ctx_.arbiter->gain_db() + 4));
            } else cycle_brightness();
        }
    } else if (mode_ == UiMode::kPower && y >= 1020 && y <= 1145) {
        int col = std::clamp((x * 3) / kPW, 0, 2);
        if (col == 0) cycle_brightness();
        else if (col == 1) cycle_rotation();
        else if (ctx_.power) ctx_.power->clear_shield_if_recovered();
    }
}

void UiApp::poll_inputs() {
    if (ctx_.keyboard && ctx_.keyboard->is_ready()) {
        KeyEvent ev;
        while (ctx_.keyboard->poll_event(&ev)) {
            handle_key(ev);
        }
    }
    if (ctx_.touch && ctx_.touch->is_ready() && ctx_.display) {
        TouchPoint pt;
        bool down = ctx_.touch->read(&pt);
        if (down && !touch_was_down_) {
            int lx = 0, ly = 0;
            ctx_.display->map_touch(pt.x, pt.y, &lx, &ly);
            handle_touch(lx, ly);
        }
        touch_was_down_ = down;
    }
}

// =============================================================================
// LANDSCAPE UI (1232 x 568) — Default when Keyboard is Docked
// =============================================================================

void UiApp::draw_land_header() {
    auto* d = ctx_.display;
    d->draw_hline(kCornerPadX, kLHeaderH - 1, kLW - 2 * kCornerPadX, color::kGrid);

    BatteryTelemetry b = ctx_.power ? ctx_.power->telemetry() : BatteryTelemetry{};
    PowerTier tier = ctx_.power ? ctx_.power->tier() : PowerTier::kNormal;
    uint16_t tier_col = (tier == PowerTier::kNormal) ? color::kGreen :
                        (tier == PowerTier::kEcoThrottle ? color::kAmber : color::kRed);
    const char* tier_str = (tier == PowerTier::kNormal) ? "NORM" :
                           (tier == PowerTier::kEcoThrottle ? "ECO" : "SHLD");

    d->draw_text(kCornerPadX, 12, "P4 SDR-LP", color::kCyan, color::kBlack, 2);
    d->draw_rect(kCornerPadX + 156, 10, 82, 28, tier_col);
    d->draw_text(kCornerPadX + 165, 13, tier_str, tier_col, color::kBlack, 2);

    char bstr[96];
    bool aud = ctx_.audio && ctx_.audio->is_enabled();
    if (b.valid) {
        snprintf(bstr, sizeof(bstr), "%u.%02uV %+dmA (%+ldmW) %u%% AUD:%s BRI:%u%%",
                 b.voltage_mv / 1000, (b.voltage_mv % 1000) / 10,
                 b.current_ma, static_cast<long>(b.power_mw), b.soc_percent,
                 aud ? "ON" : "OFF",
                 static_cast<unsigned>((d->brightness() * 100U) / 255U));
    } else {
        snprintf(bstr, sizeof(bstr), "USB PWR  AUD:%s  BRI:%u%%",
                 aud ? "ON" : "OFF",
                 static_cast<unsigned>((d->brightness() * 100U) / 255U));
    }
    d->draw_text(kCornerPadX + 252, 13, bstr, tier_col, color::kBlack, 2);

    int rot_x = kLW - kCornerPadX - 96;
    d->draw_rect(rot_x, 10, 96, 28, color::kMidGray);
    d->draw_text(rot_x + 12, 16, "F11:ROT", color::kLightGray, color::kBlack, 1);
}

void UiApp::draw_land_bars() {
    auto* d = ctx_.display;
    RadioId active = ctx_.arbiter ? ctx_.arbiter->active_id() : RadioId::kOff;

    // Left: 6 exclusive radio buttons (x = 28..670)
    int rw = (670 - kPadX) / 6;
    for (int i = 0; i < 6; ++i) {
        int bx = kPadX + i * rw + 2;
        int w = rw - 4;
        bool sel = (kRadioOrder[i] == active);
        uint16_t col = sel ? (kRadioOrder[i] == RadioId::kOff ? color::kCyan : color::kGreen) : color::kGrid;
        if (sel) d->fill_rect(bx, kLBarY + 2, w, kLBarH - 4, color::kDarkGray);
        d->draw_rect(bx, kLBarY + 2, w, kLBarH - 4, col);
        char lbl[16];
        if (i == 0) snprintf(lbl, sizeof(lbl), "OFF");
        else        snprintf(lbl, sizeof(lbl), "F%d:%s", i, RadioArbiter::radio_name(kRadioOrder[i]));
        d->draw_text(bx + 6, kLBarY + 14, lbl, sel ? col : color::kLightGray, color::kBlack, 1);
    }

    // Right: 5 mode tabs (x = 686..1204)
    int tw = (kLW - kPadX - 686) / 5;
    for (int i = 0; i < 5; ++i) {
        int tx = 686 + i * tw + 2;
        int w = tw - 4;
        bool sel = (static_cast<int>(mode_) == i);
        uint16_t col = sel ? color::kCyan : color::kGrid;
        if (sel) d->fill_rect(tx, kLBarY + 2, w, kLBarH - 4, color::kDarkGray);
        d->draw_rect(tx, kLBarY + 2, w, kLBarH - 4, col);
        d->draw_text(tx + 8, kLBarY + 11, kModeNames[i], sel ? color::kCyan : color::kMidGray, color::kBlack, 2);
    }
}

void UiApp::draw_land_spectrum() {
    auto* d = ctx_.display;

    // Left: Wide Spectrum (y = 100..272) + Waterfall (y = 278..518)
    const int sx = kPadX, sy = kLBodyY + 2, sw = 876, sh = 172;
    d->draw_rect(sx, sy, sw, sh, color::kGrid);
    for (int g = 1; g < 4; ++g) d->draw_hline(sx + 1, sy + (sh * g) / 4, sw - 2, color::kGrid);
    d->draw_vline(sx + sw / 2, sy + 1, sh - 2, color::kDimGreen);

    float peak_dbm = -115.0f;
    int peak_bin = 128;
    if (ctx_.fft) ctx_.fft->copy_spectrum(spec_buf_, &peak_dbm, &peak_bin);

    float fl = ctx_.fft ? ctx_.fft->floor_dbm() : -110.0f;
    float ce = ctx_.fft ? ctx_.fft->ceil_dbm() : -35.0f;
    int prev_x = sx + 2, prev_y = sy + sh - 2;
    for (int i = 0; i < FftWaterfall::kBins; ++i) {
        float t = std::clamp((spec_buf_[i] - fl) / (ce - fl), 0.0f, 1.0f);
        int px = sx + 2 + (i * (sw - 4)) / (FftWaterfall::kBins - 1);
        int py = sy + sh - 3 - static_cast<int>(t * (sh - 6));
        if (i > 0) d->draw_line(prev_x, prev_y, px, py, color::kGreen);
        prev_x = px; prev_y = py;
    }

    // Bottom-left waterfall/controls stay safely clear of rounded bottom corners (y <= 514)
    const int wx = kPadX, wy = 278, ww = 876, wh = 236;
    d->draw_rect(wx, wy, ww, wh, color::kGrid);
    if (ctx_.fft) {
        const int draw_rows = std::min(FftWaterfall::kWaterfallRows, (wh - 4) / 2);
        for (int r = 0; r < draw_rows; ++r) {
            ctx_.fft->copy_waterfall_row(r, wf_row_buf_);
            int y0 = wy + 2 + r * 2;
            for (int i = 0; i < FftWaterfall::kBins; ++i) {
                uint16_t c = wf_row_buf_[i];
                if (c == color::kBlack) continue;  // Skip black pixels (already cleared!) = faster & lower CPU
                int x0 = wx + 2 + (i * (ww - 4)) / FftWaterfall::kBins;
                int x1 = wx + 2 + ((i + 1) * (ww - 4)) / FftWaterfall::kBins;
                d->fill_rect(x0, y0, std::max(1, x1 - x0), 2, c);
            }
        }
    }

    // Right Sidebar (x = 918..1204)
    const int rx = 918;
    char fbuf[36];
    format_freq_mhz(ctx_.arbiter ? ctx_.arbiter->frequency_hz() : 0, fbuf, sizeof(fbuf));
    d->draw_text(rx, 102, fbuf, color::kGreen, color::kBlack, 2);

    char l1[40], l2[40], l3[40];
    const char* mod = ctx_.demod ? DemodAnalog::mode_name(ctx_.demod->mode()) : "-";
    snprintf(l1, sizeof(l1), "PEAK: %.1f dBm", peak_dbm);
    snprintf(l2, sizeof(l2), "MOD:%s  G:%ddB", mod, ctx_.arbiter ? ctx_.arbiter->gain_db() : 0);
    snprintf(l3, sizeof(l3), "STEP: %lu kHz", static_cast<unsigned long>(tune_step_hz_ / 1000));
    d->draw_text(rx, 144, l1, color::kAmber, color::kBlack, 2);
    d->draw_text(rx, 178, l2, color::kLightGray, color::kBlack, 2);
    d->draw_text(rx, 212, l3, color::kMidGray, color::kBlack, 2);

    const char* btns[4][2] = {
        {"< TUNE", "TUNE >"},
        {"STEP",   (ctx_.audio && ctx_.audio->is_enabled()) ? "MUTE" : "AUDIO"},
        {mod,      "BRI"},
        {"GAIN -", "GAIN +"},
    };
    for (int r = 0; r < 4; ++r) {
        int by = 254 + r * 64;
        d->draw_rect(rx,       by, 138, 56, r < 2 ? color::kCyan : color::kMidGray);
        d->draw_text(rx + 12,  by + 16, btns[r][0], color::kWhite, color::kBlack, 2);
        d->draw_rect(rx + 146, by, 138, 56, r < 2 ? color::kCyan : color::kMidGray);
        d->draw_text(rx + 158, by + 16, btns[r][1], color::kWhite, color::kBlack, 2);
    }
}

void UiApp::draw_land_adsb() {
    auto* d = ctx_.display;
    d->draw_text(kPadX, kLBodyY + 4, "ADS-B 1090 MHz AIRCRAFT TRACKER", color::kCyan, color::kBlack, 2);
    char stat[64];
    snprintf(stat, sizeof(stat), "DF17 Frames: %lu", static_cast<unsigned long>(ctx_.adsb ? ctx_.adsb->total_frames() : 0));
    d->draw_text(560, kLBodyY + 4, stat, color::kAmber, color::kBlack, 2);

    d->draw_hline(kPadX, 136, 876, color::kGrid);
    d->draw_text(kPadX, 144, "ICAO    CALLSIGN   ALT(ft)   SPD    HDG   MSGS", color::kAmber, color::kBlack, 2);
    d->draw_hline(kPadX, 172, 876, color::kGrid);

    AircraftEntry list[10];
    int n = ctx_.adsb ? ctx_.adsb->copy_aircraft(list, 10) : 0;
    if (n == 0) {
        d->draw_text(kPadX, 204, "No aircraft decoded yet.", color::kMidGray, color::kBlack, 2);
        d->draw_text(kPadX, 240, "Select RTL-SDR (F4) or HackRF (F5), then press T / tap TUNE 1090.", color::kLightGray, color::kBlack, 2);
    } else {
        for (int i = 0; i < n && i < 9; ++i) {
            char row[80];
            snprintf(row, sizeof(row), "%06lX  %-8s  %6ld   %3dkt  %3d   %lu",
                     static_cast<unsigned long>(list[i].icao),
                     list[i].callsign[0] ? list[i].callsign : "--------",
                     static_cast<long>(list[i].altitude_ft),
                     list[i].speed_kt, list[i].heading_deg,
                     static_cast<unsigned long>(list[i].msg_count));
            d->draw_text(kPadX, 184 + i * 36, row, color::kGreen, color::kBlack, 2);
        }
    }

    d->draw_rect(918, 160, 286, 76, color::kGreen);
    d->draw_text(948, 188, "TUNE 1090 MHz", color::kGreen, color::kBlack, 2);
    d->draw_rect(918, 260, 286, 76, color::kAmber);
    d->draw_text(978, 288, "CLEAR LIST", color::kAmber, color::kBlack, 2);
}

void UiApp::draw_land_digital() {
    auto* d = ctx_.display;
    char hdr[80];
    if (!digital_is_p25_) {
        snprintf(hdr, sizeof(hdr), "POCSAG PAGER (%u baud)   Syncs: %lu",
                 ctx_.pocsag ? ctx_.pocsag->baud() : 1200,
                 static_cast<unsigned long>(ctx_.pocsag ? ctx_.pocsag->sync_count() : 0));
    } else {
        snprintf(hdr, sizeof(hdr), "P25 PHASE 1 C4FM   Frames: %lu",
                 static_cast<unsigned long>(ctx_.p25 ? ctx_.p25->frame_count() : 0));
    }
    d->draw_text(kPadX, kLBodyY + 4, hdr, color::kCyan, color::kBlack, 2);
    d->draw_hline(kPadX, 136, 876, color::kGrid);

    if (!digital_is_p25_) {
        PocsagMessage msgs[6];
        int n = ctx_.pocsag ? ctx_.pocsag->copy_messages(msgs, 6) : 0;
        if (n == 0) {
            d->draw_text(kPadX, 170, "Listening on 24 kHz NFM discriminator...", color::kMidGray, color::kBlack, 2);
            d->draw_text(kPadX, 208, "Press D to toggle POCSAG / P25 C4FM.", color::kLightGray, color::kBlack, 2);
        } else {
            for (int i = 0; i < n && i < 6; ++i) {
                char l1[48];
                snprintf(l1, sizeof(l1), "RIC %07lu [F%u]: ", static_cast<unsigned long>(msgs[i].address), msgs[i].func);
                d->draw_text(kPadX, 150 + i * 58, l1, color::kAmber, color::kBlack, 2);
                d->draw_text(kPadX + 280, 150 + i * 58, msgs[i].text, color::kGreen, color::kBlack, 2);
            }
        }
    } else {
        P25FrameEvent evs[8];
        int n = ctx_.p25 ? ctx_.p25->copy_events(evs, 8) : 0;
        if (n == 0) {
            d->draw_text(kPadX, 170, "Waiting for P25 C4FM 48-bit Frame Sync...", color::kMidGray, color::kBlack, 2);
        } else {
            for (int i = 0; i < n && i < 8; ++i) {
                char line[72];
                snprintf(line, sizeof(line), "NAC: 0x%03X   DUID: 0x%X   %s",
                         evs[i].nac, evs[i].duid, evs[i].duid_name);
                d->draw_text(kPadX, 150 + i * 42, line, color::kGreen, color::kBlack, 2);
            }
        }
    }

    d->draw_rect(918, 160, 286, 76, color::kCyan);
    d->draw_text(948, 188, digital_is_p25_ ? "MODE: P25" : "MODE: POCSAG", color::kCyan, color::kBlack, 2);
    d->draw_rect(918, 260, 286, 76, color::kAmber);
    d->draw_text(972, 288, "CYCLE BAUD", color::kAmber, color::kBlack, 2);
}

void UiApp::draw_land_subghz() {
    auto* d = ctx_.display;
    char fbuf[36];
    format_freq_mhz(ctx_.arbiter ? ctx_.arbiter->frequency_hz() : 433920000ULL, fbuf, sizeof(fbuf));
    d->draw_text(kPadX, kLBodyY + 4, "SUB-GHZ SCANNER & .SUB CAPTURE", color::kCyan, color::kBlack, 2);
    d->draw_text(570, kLBodyY + 4, fbuf, color::kGreen, color::kBlack, 2);

    // Top-left: Sub-GHz spectrum
    const int sx = kPadX, sy = 136, sw = 876, sh = 172;
    d->draw_rect(sx, sy, sw, sh, color::kGrid);
    float peak_dbm = -115.0f;
    int peak_bin = 128;
    if (ctx_.fft) ctx_.fft->copy_spectrum(spec_buf_, &peak_dbm, &peak_bin);
    int prev_x = sx + 2, prev_y = sy + sh - 2;
    for (int i = 0; i < FftWaterfall::kBins; ++i) {
        float t = std::clamp((spec_buf_[i] + 115.0f) / 75.0f, 0.0f, 1.0f);
        int px = sx + 2 + (i * (sw - 4)) / (FftWaterfall::kBins - 1);
        int py = sy + sh - 3 - static_cast<int>(t * (sh - 6));
        if (i > 0) d->draw_line(prev_x, prev_y, px, py, color::kAmber);
        prev_x = px; prev_y = py;
    }

    // Bottom-left: OOK pulse waveform preview
    const int px0 = kPadX, py0 = 320, pw = 876, ph = 166;
    d->draw_rect(px0, py0, pw, ph, color::kGrid);
    if (ctx_.subghz && ctx_.subghz->last_pulse_count() > 0) {
        size_t n = std::min<size_t>(ctx_.subghz->last_pulse_count(), 160);
        const int32_t* p = ctx_.subghz->last_pulses();
        int cx = px0 + 4;
        for (size_t i = 0; i < n && cx < px0 + pw - 6; ++i) {
            bool hi = p[i] > 0;
            int w = std::clamp<int>(std::abs(p[i]) / 120, 2, 24);
            int y = hi ? (py0 + 28) : (py0 + ph - 28);
            d->draw_hline(cx, y, w, hi ? color::kGreen : color::kDimGreen);
            if (i > 0) d->draw_vline(cx, py0 + 28, ph - 56, color::kDimGreen);
            cx += w;
        }
    } else {
        d->draw_text(px0 + 18, py0 + 70, "Select CC1101 (F2), pick band, press R / REC to capture .sub", color::kMidGray, color::kBlack, 2);
    }
    if (ctx_.subghz) d->draw_text(kPadX, 494, ctx_.subghz->last_status(), color::kAmber, color::kBlack, 2);

    // Right sidebar: band presets + capture
    const char* bands[4] = {"315.00 MHz", "433.92 MHz", "868.35 MHz", "915.00 MHz"};
    for (int i = 0; i < 4; ++i) {
        int by = 170 + i * 52;
        d->draw_rect(918, by, 286, 44, color::kCyan);
        d->draw_text(962, by + 10, bands[i], color::kWhite, color::kBlack, 2);
    }
    d->draw_rect(918, 400, 286, 86, color::kRed);
    d->draw_text(944, 430, "CAPTURE .SUB", color::kRed, color::kBlack, 2);
}

void UiApp::draw_land_power() {
    auto* d = ctx_.display;
    BatteryTelemetry b = ctx_.power ? ctx_.power->telemetry() : BatteryTelemetry{};
    RailStatus r = ctx_.power ? ctx_.power->rails() : RailStatus{};

    // Column 1: Live BQ27220 Telemetry (x = 28..450)
    int y = kLBodyY + 8;
    auto c1 = [&](const char* txt, uint16_t col) { d->draw_text(kPadX, y, txt, col, color::kBlack, 2); y += 36; };
    c1("BQ27220 FUEL GAUGE:", color::kCyan);
    char buf[72];
    snprintf(buf, sizeof(buf), "Voltage: %u mV (min %u)", b.voltage_mv, ctx_.power ? ctx_.power->min_voltage_mv() : 0);
    c1(buf, color::kGreen);
    snprintf(buf, sizeof(buf), "Current: %+d mA (avg %+d)", b.current_ma, b.avg_current_ma);
    c1(buf, color::kGreen);
    snprintf(buf, sizeof(buf), "Power:   %+ld mW (pk %u mA)", static_cast<long>(b.power_mw), ctx_.power ? ctx_.power->peak_discharge_ma() : 0);
    c1(buf, color::kAmber);
    snprintf(buf, sizeof(buf), "Charge:  %u%% (%u/%u mAh)", b.soc_percent, b.remaining_mah, b.full_charge_mah);
    c1(buf, color::kLightGray);
    snprintf(buf, sizeof(buf), "Temp:    %.1f C  %s", b.temp_c, b.charging ? "[USB CHG]" : "[BATTERY]");
    c1(buf, color::kLightGray);
    y += 14;
    c1("V1.0 USB-A NOTE:", color::kAmber);
    d->draw_text(kPadX, y, "USB SDR needs 5V on P4 USB-C.", color::kMidGray, color::kBlack, 2);
    d->draw_text(kPadX, y + 32, "Never loop kbd 5V into P4 USB-C!", color::kRed, color::kBlack, 2);

    // Column 2: Hardware Power Gates (x = 470..900)
    int y2 = kLBodyY + 8;
    auto c2 = [&](const char* txt, uint16_t col) { d->draw_text(470, y2, txt, col, color::kBlack, 2); y2 += 36; };
    c2("HARDWARE POWER GATES:", color::kCyan);
    c2("ESP32-C6 WiFi/BT : HARD OFF", color::kGreen);
    c2("Camera SGM38121  : HARD OFF", color::kGreen);
    c2("Ethernet + GPS   : HARD OFF", color::kGreen);
    snprintf(buf, sizeof(buf), "Audio Amp (IO6)  : %s", r.audio_en ? "ON" : "OFF (0 mA)");
    c2(buf, r.audio_en ? color::kAmber : color::kGreen);
    snprintf(buf, sizeof(buf), "Kbd T-MixRF Rail : %s", r.kbd_t_mix_rf_en ? "ON" : "OFF (0 mA)");
    c2(buf, r.kbd_t_mix_rf_en ? color::kAmber : color::kGreen);
    snprintf(buf, sizeof(buf), "Shield Saves: %lu  Heals: %lu",
             static_cast<unsigned long>(r.brownout_saves), static_cast<unsigned long>(r.expander_heals));
    c2(buf, color::kLightGray);
    c2("DPI Clock: 48 MHz (VSYNC 2xFB)", color::kMidGray);
    if (ctx_.power) {
        d->draw_text(470, y2, ctx_.power->last_reset_summary(), color::kAmber, color::kBlack, 1);
    }

    // Column 3: Controls (x = 918..1204)
    d->draw_rect(918, 160, 286, 68, color::kCyan);
    d->draw_text(944, 182, "AMOLED BRIGHT", color::kWhite, color::kBlack, 2);
    d->draw_rect(918, 245, 286, 68, color::kAmber);
    d->draw_text(944, 267, "KBD BACKLIGHT", color::kWhite, color::kBlack, 2);
    d->draw_rect(918, 330, 286, 68, color::kLightGray);
    d->draw_text(944, 352, "ROTATE (F11)", color::kWhite, color::kBlack, 2);
    d->draw_rect(918, 415, 286, 68, color::kGreen);
    d->draw_text(944, 437, "CLEAR SHIELD", color::kGreen, color::kBlack, 2);
}

void UiApp::draw_land_footer() {
    auto* d = ctx_.display;
    d->draw_hline(kCornerPadX, kLFooterY, kLW - 2 * kCornerPadX, color::kGrid);
    d->draw_text(kCornerPadX, kLFooterY + 12, toast_, color::kLightGray, color::kBlack, 2);
}

void UiApp::render_landscape() {
    draw_land_header();
    draw_land_bars();
    switch (mode_) {
        case UiMode::kSpectrum: draw_land_spectrum(); break;
        case UiMode::kAdsb:     draw_land_adsb();     break;
        case UiMode::kDigital:  draw_land_digital();  break;
        case UiMode::kSubGhz:   draw_land_subghz();   break;
        case UiMode::kPower:    draw_land_power();    break;
    }
    draw_land_footer();
}

// =============================================================================
// PORTRAIT UI (568 x 1232) — Fallback when Undocked or Selected via F11
// =============================================================================

void UiApp::draw_port_header() {
    auto* d = ctx_.display;
    d->draw_hline(76, kPHeaderH - 1, kPW - 152, color::kGrid);
    BatteryTelemetry b = ctx_.power ? ctx_.power->telemetry() : BatteryTelemetry{};
    PowerTier tier = ctx_.power ? ctx_.power->tier() : PowerTier::kNormal;
    uint16_t tier_col = (tier == PowerTier::kNormal) ? color::kGreen :
                        (tier == PowerTier::kEcoThrottle ? color::kAmber : color::kRed);
    d->draw_text(76, 16, "P4 SDR", color::kCyan, color::kBlack, 2);
    char bstr[48];
    if (b.valid) snprintf(bstr, sizeof(bstr), "%u.%02uV %+dmA", b.voltage_mv / 1000, (b.voltage_mv % 1000) / 10, b.current_ma);
    else         snprintf(bstr, sizeof(bstr), "USB PWR");
    d->draw_text(210, 16, bstr, tier_col, color::kBlack, 2);
}

void UiApp::draw_port_radio_bar() {
    auto* d = ctx_.display;
    RadioId active = ctx_.arbiter ? ctx_.arbiter->active_id() : RadioId::kOff;
    int bw = kPW / 6;
    for (int i = 0; i < 6; ++i) {
        int bx = i * bw + 3;
        bool sel = (kRadioOrder[i] == active);
        uint16_t col = sel ? color::kGreen : color::kGrid;
        d->draw_rect(bx, kPRadioBarY + 2, bw - 6, kPRadioBarH - 4, col);
        d->draw_text(bx + 6, kPRadioBarY + 18, RadioArbiter::radio_name(kRadioOrder[i]), sel ? col : color::kLightGray, color::kBlack, 2);
    }
}

void UiApp::draw_port_mode_tabs() {
    auto* d = ctx_.display;
    int tw = kPW / 5;
    for (int i = 0; i < 5; ++i) {
        int tx = i * tw + 3;
        bool sel = (static_cast<int>(mode_) == i);
        d->draw_rect(tx, kPModeTabY + 4, tw - 6, kPModeTabH - 8, sel ? color::kCyan : color::kGrid);
        d->draw_text(tx + 8, kPModeTabY + 16, kModeNames[i], sel ? color::kCyan : color::kMidGray, color::kBlack, 2);
    }
}

void UiApp::draw_port_spectrum() {
    auto* d = ctx_.display;
    char fbuf[36];
    format_freq_mhz(ctx_.arbiter ? ctx_.arbiter->frequency_hz() : 0, fbuf, sizeof(fbuf));
    d->draw_text(16, kPBodyY + 12, fbuf, color::kGreen, color::kBlack, 3);
    const int sx = 12, sy = 290, sw = 544, sh = 240;
    d->draw_rect(sx, sy, sw, sh, color::kGrid);
    float peak_dbm = -115.0f;
    int peak_bin = 128;
    if (ctx_.fft) ctx_.fft->copy_spectrum(spec_buf_, &peak_dbm, &peak_bin);
    int prev_x = sx + 2, prev_y = sy + sh - 2;
    for (int i = 0; i < FftWaterfall::kBins; ++i) {
        float t = std::clamp((spec_buf_[i] + 110.0f) / 75.0f, 0.0f, 1.0f);
        int px = sx + 2 + (i * (sw - 4)) / (FftWaterfall::kBins - 1);
        int py = sy + sh - 3 - static_cast<int>(t * (sh - 6));
        if (i > 0) d->draw_line(prev_x, prev_y, px, py, color::kGreen);
        prev_x = px; prev_y = py;
    }
    const char* r0[4] = {"< TUNE", "TUNE >", "STEP", "AUDIO"};
    int cw = (kPW - 24) / 4;
    for (int i = 0; i < 4; ++i) {
        d->draw_rect(12 + i * cw + 3, 992, cw - 6, 62, color::kCyan);
        d->draw_text(20 + i * cw, 1012, r0[i], color::kWhite, color::kBlack, 2);
    }
}

void UiApp::draw_port_adsb()   { ctx_.display->draw_text(20, 260, "ADS-B (Rotate to Landscape via F11)", color::kCyan, color::kBlack, 2); }
void UiApp::draw_port_digital(){ ctx_.display->draw_text(20, 260, "DIGITAL (Rotate to Landscape via F11)", color::kCyan, color::kBlack, 2); }
void UiApp::draw_port_subghz() { ctx_.display->draw_text(20, 260, "SUB-GHZ (Rotate to Landscape via F11)", color::kCyan, color::kBlack, 2); }
void UiApp::draw_port_power() {
    auto* d = ctx_.display;
    BatteryTelemetry b = ctx_.power ? ctx_.power->telemetry() : BatteryTelemetry{};
    char buf[64];
    snprintf(buf, sizeof(buf), "VBAT: %u mV  I: %+d mA  %u%%", b.voltage_mv, b.current_ma, b.soc_percent);
    d->draw_text(20, 260, buf, color::kGreen, color::kBlack, 2);
    d->draw_rect(195, 1050, 178, 76, color::kCyan);
    d->draw_text(215, 1076, "ROTATE", color::kWhite, color::kBlack, 2);
}

void UiApp::draw_port_footer() {
    auto* d = ctx_.display;
    d->draw_hline(76, kPFooterY, kPW - 152, color::kGrid);
    d->draw_text(76, kPFooterY + 12, toast_, color::kLightGray, color::kBlack, 2);
}

void UiApp::render_portrait() {
    draw_port_header();
    draw_port_radio_bar();
    draw_port_mode_tabs();
    switch (mode_) {
        case UiMode::kSpectrum: draw_port_spectrum(); break;
        case UiMode::kAdsb:     draw_port_adsb();     break;
        case UiMode::kDigital:  draw_port_digital();  break;
        case UiMode::kSubGhz:   draw_port_subghz();   break;
        case UiMode::kPower:    draw_port_power();    break;
    }
    draw_port_footer();
}

void UiApp::render_frame() {
    if (!ctx_.display || !ctx_.display->is_ready()) return;
    ctx_.display->service_pending_commands();
    ctx_.display->clear(color::kBlack);
    if (ctx_.display->is_landscape()) {
        render_landscape();
    } else {
        render_portrait();
    }
    ctx_.display->present();
}
