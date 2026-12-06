#include "ui/ui_app.h"
#include "sdkconfig.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace {
constexpr int kW = 568;
constexpr int kH = 1232;

// Vertical layout bands (568x1232 true-black AMOLED)
constexpr int kHeaderY    = 0;
constexpr int kHeaderH    = 68;
constexpr int kRadioBarY  = 72;
constexpr int kRadioBarH  = 64;
constexpr int kModeTabY   = 142;
constexpr int kModeTabH   = 56;
constexpr int kBodyY      = 206;
constexpr int kBodyH      = 956;
constexpr int kFooterY    = 1168;
constexpr int kFooterH    = 64;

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
    ctx_.display->ramp_brightness(next, 10, 8);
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

void UiApp::handle_touch(int x, int y) {
    // 1. Radio Selector Strip (6 buttons across 568 px)
    if (y >= kRadioBarY && y < kRadioBarY + kRadioBarH) {
        int idx = std::clamp((x * 6) / kW, 0, 5);
        switch_radio(kRadioOrder[idx]);
        return;
    }

    // 2. Mode Tabs (5 buttons across 568 px)
    if (y >= kModeTabY && y < kModeTabY + kModeTabH) {
        int idx = std::clamp((x * 5) / kW, 0, 4);
        mode_ = static_cast<UiMode>(idx);
        return;
    }

    // 3. Mode-specific interactive controls inside body
    if (mode_ == UiMode::kSpectrum && y >= 990 && y <= 1140) {
        int col = std::clamp((x * 4) / kW, 0, 3);
        int row = (y < 1065) ? 0 : 1;
        if (row == 0) {
            if (col == 0) tune_by_steps(-1);
            else if (col == 1) tune_by_steps(+1);
            else if (col == 2) {
                tune_step_hz_ = (tune_step_hz_ == 10000) ? 100000 :
                                (tune_step_hz_ == 100000) ? 1000000 : 10000;
                snprintf(toast_, sizeof(toast_), "Step: %lu kHz", static_cast<unsigned long>(tune_step_hz_ / 1000));
            } else {
                toggle_audio();
            }
        } else {
            if (col == 0 && ctx_.demod) {
                AnalogMod m = ctx_.demod->mode();
                ctx_.demod->set_mode(m == AnalogMod::kWfm ? AnalogMod::kNfm :
                                     (m == AnalogMod::kNfm ? AnalogMod::kAm : AnalogMod::kWfm));
            } else if (col == 1 && ctx_.arbiter) {
                ctx_.arbiter->set_gain_db(std::max(0, ctx_.arbiter->gain_db() - 4));
            } else if (col == 2 && ctx_.arbiter) {
                ctx_.arbiter->set_gain_db(std::min(49, ctx_.arbiter->gain_db() + 4));
            } else {
                cycle_brightness();
            }
        }
    } else if (mode_ == UiMode::kAdsb && y >= 1060 && y <= 1145) {
        if (x < kW / 2 && ctx_.arbiter) {
            ctx_.arbiter->set_sample_rate(2000000);
            ctx_.arbiter->set_frequency(1090000000ULL);
            snprintf(toast_, sizeof(toast_), "Tuned 1090 MHz @ 2.0 Msps");
        } else if (ctx_.adsb) {
            ctx_.adsb->clear();
            snprintf(toast_, sizeof(toast_), "Aircraft table cleared");
        }
    } else if (mode_ == UiMode::kDigital && y >= 1060 && y <= 1145) {
        if (x < kW / 2) {
            digital_is_p25_ = !digital_is_p25_;
        } else if (ctx_.pocsag) {
            uint16_t b = ctx_.pocsag->baud();
            ctx_.pocsag->set_baud(b == 512 ? 1200 : (b == 1200 ? 2400 : 512));
        }
    } else if (mode_ == UiMode::kSubGhz && y >= 1000 && y <= 1145) {
        if (y < 1070) {
            const uint64_t presets[4] = {315000000ULL, 433920000ULL, 868350000ULL, 915000000ULL};
            int idx = std::clamp((x * 4) / kW, 0, 3);
            if (ctx_.arbiter) ctx_.arbiter->set_frequency(presets[idx]);
        } else {
            trigger_subghz_capture();
        }
    } else if (mode_ == UiMode::kPower && y >= 1020 && y <= 1145) {
        int col = std::clamp((x * 3) / kW, 0, 2);
        if (col == 0) cycle_brightness();
        else if (col == 1) cycle_kbd_backlight();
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
    if (ctx_.touch && ctx_.touch->is_ready()) {
        TouchPoint pt;
        bool down = ctx_.touch->read(&pt);
        if (down && !touch_was_down_) {
            handle_touch(pt.x, pt.y);
        }
        touch_was_down_ = down;
    }
}

void UiApp::draw_header() {
    auto* d = ctx_.display;
    d->draw_hline(0, kHeaderH - 1, kW, color::kGrid);

    BatteryTelemetry b = ctx_.power ? ctx_.power->telemetry() : BatteryTelemetry{};
    PowerTier tier = ctx_.power ? ctx_.power->tier() : PowerTier::kNormal;

    uint16_t tier_col = (tier == PowerTier::kNormal) ? color::kGreen :
                        (tier == PowerTier::kEcoThrottle ? color::kAmber : color::kRed);
    const char* tier_str = (tier == PowerTier::kNormal) ? "NORM" :
                           (tier == PowerTier::kEcoThrottle ? "ECO" : "SHIELD");

    d->draw_text(12, 10, "P4 SDR-LP", color::kCyan, color::kBlack, 2);

    // Tier pill
    d->draw_rect(176, 8, 96, 28, tier_col);
    d->draw_text(184, 12, tier_str, tier_col, color::kBlack, 2);

    // Live BQ27220 battery readout
    char bstr[48];
    if (b.valid) {
        snprintf(bstr, sizeof(bstr), "%u.%02uV %+dmA %u%%",
                 b.voltage_mv / 1000, (b.voltage_mv % 1000) / 10, b.current_ma, b.soc_percent);
    } else {
        snprintf(bstr, sizeof(bstr), "USB / NO BATT");
    }
    d->draw_text(286, 12, bstr, tier_col, color::kBlack, 2);

    // Second line: power in mW + audio state + brightness
    char l2[64];
    bool aud = ctx_.audio && ctx_.audio->is_enabled();
    snprintf(l2, sizeof(l2), "PWR:%+ldmW  AUD:%s  BRI:%u%%",
             static_cast<long>(b.valid ? b.power_mw : 0),
             aud ? "ON" : "OFF",
             static_cast<unsigned>((d->brightness() * 100U) / 255U));
    d->draw_text(12, 42, l2, color::kMidGray, color::kBlack, 2);
}

void UiApp::draw_radio_bar() {
    auto* d = ctx_.display;
    RadioId active = ctx_.arbiter ? ctx_.arbiter->active_id() : RadioId::kOff;
    int bw = kW / 6;

    for (int i = 0; i < 6; ++i) {
        int bx = i * bw + 3;
        int w = bw - 6;
        bool sel = (kRadioOrder[i] == active);
        uint16_t border = sel ? (kRadioOrder[i] == RadioId::kOff ? color::kCyan : color::kGreen)
                              : color::kGrid;
        if (sel) {
            d->fill_rect(bx, kRadioBarY + 2, w, kRadioBarH - 4, color::kDarkGray);
        }
        d->draw_rect(bx, kRadioBarY + 2, w, kRadioBarH - 4, border);

        const char* lbl = RadioArbiter::radio_name(kRadioOrder[i]);
        d->draw_text(bx + 6, kRadioBarY + 12, lbl, sel ? border : color::kLightGray, color::kBlack, 2);

        char key_hint[8];
        if (i == 0) snprintf(key_hint, sizeof(key_hint), "Esc");
        else snprintf(key_hint, sizeof(key_hint), "F%d", i);
        d->draw_text(bx + 6, kRadioBarY + 38, key_hint, color::kMidGray, color::kBlack, 1);
    }
}

void UiApp::draw_mode_tabs() {
    auto* d = ctx_.display;
    int tw = kW / 5;
    for (int i = 0; i < 5; ++i) {
        int tx = i * tw + 3;
        int w = tw - 6;
        bool sel = (static_cast<int>(mode_) == i);
        uint16_t col = sel ? color::kCyan : color::kGrid;
        d->draw_rect(tx, kModeTabY + 4, w, kModeTabH - 8, col);
        d->draw_text(tx + 8, kModeTabY + 16, kModeNames[i], sel ? color::kCyan : color::kMidGray, color::kBlack, 2);
    }
}

void UiApp::draw_spectrum_view() {
    auto* d = ctx_.display;
    uint64_t freq = ctx_.arbiter ? ctx_.arbiter->frequency_hz() : 0;
    char fbuf[36];
    format_freq_mhz(freq, fbuf, sizeof(fbuf));
    d->draw_text(16, kBodyY + 8, fbuf, color::kGreen, color::kBlack, 3);

    float peak_dbm = -115.0f;
    int peak_bin = 128;
    if (ctx_.fft) ctx_.fft->copy_spectrum(spec_buf_, &peak_dbm, &peak_bin);

    char meta[72];
    const char* mod = ctx_.demod ? DemodAnalog::mode_name(ctx_.demod->mode()) : "-";
    snprintf(meta, sizeof(meta), "PK:%.1fdBm  %s  G:%ddB  STEP:%lukHz",
             peak_dbm, mod, ctx_.arbiter ? ctx_.arbiter->gain_db() : 0,
             static_cast<unsigned long>(tune_step_hz_ / 1000));
    d->draw_text(16, kBodyY + 52, meta, color::kLightGray, color::kBlack, 2);

    // Spectrum Box (y = 290..540)
    const int sx = 12, sy = 292, sw = 544, sh = 240;
    d->draw_rect(sx, sy, sw, sh, color::kGrid);
    for (int g = 1; g < 4; ++g) {
        d->draw_hline(sx + 1, sy + (sh * g) / 4, sw - 2, color::kGrid);
    }
    d->draw_vline(sx + sw / 2, sy + 1, sh - 2, color::kDimGreen);  // Center tune cursor

    float fl = ctx_.fft ? ctx_.fft->floor_dbm() : -110.0f;
    float ce = ctx_.fft ? ctx_.fft->ceil_dbm() : -35.0f;
    int prev_x = sx + 1;
    int prev_y = sy + sh - 2;
    for (int i = 0; i < FftWaterfall::kBins; ++i) {
        float t = std::clamp((spec_buf_[i] - fl) / (ce - fl), 0.0f, 1.0f);
        int px = sx + 2 + (i * (sw - 4)) / (FftWaterfall::kBins - 1);
        int py = sy + sh - 3 - static_cast<int>(t * (sh - 6));
        if (i > 0) d->draw_line(prev_x, prev_y, px, py, color::kGreen);
        prev_x = px;
        prev_y = py;
    }

    // Waterfall Box (y = 546..978, 216 rows x 2 px vertical = 432 px tall)
    const int wx = 12, wy = 546, ww = 544, wh = 432;
    d->draw_rect(wx, wy, ww, wh, color::kGrid);
    if (ctx_.fft) {
        uint16_t* fb = d->back_buffer();
        const int draw_rows = std::min(FftWaterfall::kWaterfallRows, (wh - 4) / 2);
        for (int r = 0; r < draw_rows; ++r) {
            ctx_.fft->copy_waterfall_row(r, wf_row_buf_);
            int y0 = wy + 2 + r * 2;
            uint16_t* dst0 = fb + y0 * kW + wx + 2;
            uint16_t* dst1 = fb + (y0 + 1) * kW + wx + 2;
            for (int col = 0; col < ww - 4; ++col) {
                int bin = (col * FftWaterfall::kBins) / (ww - 4);
                uint16_t c = wf_row_buf_[bin];
                dst0[col] = c;
                dst1[col] = c;
            }
        }
    }

    // Bottom Touch Control Grid (2 rows x 4 cols, y = 992..1140)
    const char* r0[4] = {"< TUNE", "TUNE >", "STEP", (ctx_.audio && ctx_.audio->is_enabled()) ? "MUTE" : "AUDIO"};
    const char* r1[4] = {mod, "GAIN -", "GAIN +", "BRI"};
    int cw = (kW - 24) / 4;
    for (int i = 0; i < 4; ++i) {
        int bx = 12 + i * cw + 3;
        d->draw_rect(bx, 992, cw - 6, 62, color::kCyan);
        d->draw_text(bx + 12, 1012, r0[i], color::kWhite, color::kBlack, 2);

        d->draw_rect(bx, 1068, cw - 6, 62, color::kMidGray);
        d->draw_text(bx + 12, 1088, r1[i], color::kLightGray, color::kBlack, 2);
    }
}

void UiApp::draw_adsb_view() {
    auto* d = ctx_.display;
    d->draw_text(16, kBodyY + 12, "ADS-B 1090 MHz TRACKER", color::kCyan, color::kBlack, 2);

    char stat[64];
    snprintf(stat, sizeof(stat), "DF17 Frames: %lu  (Needs RTL-SDR/HackRF @ 2 Msps)",
             static_cast<unsigned long>(ctx_.adsb ? ctx_.adsb->total_frames() : 0));
    d->draw_text(16, kBodyY + 46, stat, color::kMidGray, color::kBlack, 1);

    d->draw_hline(12, kBodyY + 72, kW - 24, color::kGrid);
    d->draw_text(16, kBodyY + 80, "ICAO   CALLSIGN  ALT(ft)  SPD   HDG  MSG", color::kAmber, color::kBlack, 1);
    d->draw_hline(12, kBodyY + 100, kW - 24, color::kGrid);

    AircraftEntry list[16];
    int n = ctx_.adsb ? ctx_.adsb->copy_aircraft(list, 16) : 0;
    if (n == 0) {
        d->draw_text(16, kBodyY + 130, "No aircraft decoded yet.", color::kMidGray, color::kBlack, 2);
        d->draw_text(16, kBodyY + 170, "Select RTL-SDR (F4) or HackRF (F5)", color::kLightGray, color::kBlack, 2);
        d->draw_text(16, kBodyY + 205, "then press [T] or tap TUNE 1090.", color::kLightGray, color::kBlack, 2);
    } else {
        for (int i = 0; i < n && i < 14; ++i) {
            char row[72];
            snprintf(row, sizeof(row), "%06lX %-8s %6ld  %3dkt %3d  %lu",
                     static_cast<unsigned long>(list[i].icao),
                     list[i].callsign[0] ? list[i].callsign : "--------",
                     static_cast<long>(list[i].altitude_ft),
                     list[i].speed_kt, list[i].heading_deg,
                     static_cast<unsigned long>(list[i].msg_count));
            d->draw_text(16, kBodyY + 114 + i * 44, row, color::kGreen, color::kBlack, 2);
        }
    }

    d->draw_rect(16, 1066, 260, 68, color::kGreen);
    d->draw_text(38, 1090, "TUNE 1090 MHz", color::kGreen, color::kBlack, 2);
    d->draw_rect(292, 1066, 260, 68, color::kAmber);
    d->draw_text(350, 1090, "CLEAR LIST", color::kAmber, color::kBlack, 2);
}

void UiApp::draw_digital_view() {
    auto* d = ctx_.display;
    char hdr[64];
    if (!digital_is_p25_) {
        snprintf(hdr, sizeof(hdr), "POCSAG PAGER (%u baud)  Syncs:%lu",
                 ctx_.pocsag ? ctx_.pocsag->baud() : 1200,
                 static_cast<unsigned long>(ctx_.pocsag ? ctx_.pocsag->sync_count() : 0));
    } else {
        snprintf(hdr, sizeof(hdr), "P25 PHASE 1 C4FM  Frames:%lu",
                 static_cast<unsigned long>(ctx_.p25 ? ctx_.p25->frame_count() : 0));
    }
    d->draw_text(16, kBodyY + 12, hdr, color::kCyan, color::kBlack, 2);
    d->draw_hline(12, kBodyY + 48, kW - 24, color::kGrid);

    if (!digital_is_p25_) {
        PocsagMessage msgs[10];
        int n = ctx_.pocsag ? ctx_.pocsag->copy_messages(msgs, 10) : 0;
        if (n == 0) {
            d->draw_text(16, kBodyY + 80, "Listening on NFM discriminator...", color::kMidGray, color::kBlack, 2);
            d->draw_text(16, kBodyY + 120, "Press D to toggle POCSAG / P25.", color::kLightGray, color::kBlack, 2);
        } else {
            for (int i = 0; i < n && i < 9; ++i) {
                char line1[48];
                snprintf(line1, sizeof(line1), "RIC %07lu [F%u]",
                         static_cast<unsigned long>(msgs[i].address), msgs[i].func);
                d->draw_text(16, kBodyY + 64 + i * 86, line1, color::kAmber, color::kBlack, 2);
                d->draw_text(16, kBodyY + 94 + i * 86, msgs[i].text, color::kGreen, color::kBlack, 2);
            }
        }
    } else {
        P25FrameEvent evs[12];
        int n = ctx_.p25 ? ctx_.p25->copy_events(evs, 12) : 0;
        if (n == 0) {
            d->draw_text(16, kBodyY + 80, "Waiting for P25 C4FM Frame Sync...", color::kMidGray, color::kBlack, 2);
        } else {
            for (int i = 0; i < n && i < 12; ++i) {
                char line[64];
                snprintf(line, sizeof(line), "NAC:0x%03X  DUID:0x%X  %s",
                         evs[i].nac, evs[i].duid, evs[i].duid_name);
                d->draw_text(16, kBodyY + 64 + i * 62, line, color::kGreen, color::kBlack, 2);
            }
        }
    }

    d->draw_rect(16, 1066, 260, 68, color::kCyan);
    d->draw_text(34, 1090, digital_is_p25_ ? "MODE: P25" : "MODE: POCSAG", color::kCyan, color::kBlack, 2);
    d->draw_rect(292, 1066, 260, 68, color::kAmber);
    d->draw_text(340, 1090, "CYCLE BAUD", color::kAmber, color::kBlack, 2);
}

void UiApp::draw_subghz_view() {
    auto* d = ctx_.display;
    d->draw_text(16, kBodyY + 12, "SUB-GHZ SCANNER & .SUB CAPTURE", color::kCyan, color::kBlack, 2);

    char fbuf[36];
    format_freq_mhz(ctx_.arbiter ? ctx_.arbiter->frequency_hz() : 433920000ULL, fbuf, sizeof(fbuf));
    d->draw_text(16, kBodyY + 50, fbuf, color::kGreen, color::kBlack, 3);

    // Compact live spectrum trace (y = 310..560)
    const int sx = 12, sy = 310, sw = 544, sh = 240;
    d->draw_rect(sx, sy, sw, sh, color::kGrid);
    float peak_dbm = -115.0f;
    int peak_bin = 128;
    if (ctx_.fft) ctx_.fft->copy_spectrum(spec_buf_, &peak_dbm, &peak_bin);
    int prev_x = sx + 1, prev_y = sy + sh - 2;
    for (int i = 0; i < FftWaterfall::kBins; ++i) {
        float t = std::clamp((spec_buf_[i] + 115.0f) / 75.0f, 0.0f, 1.0f);
        int px = sx + 2 + (i * (sw - 4)) / (FftWaterfall::kBins - 1);
        int py = sy + sh - 3 - static_cast<int>(t * (sh - 6));
        if (i > 0) d->draw_line(prev_x, prev_y, px, py, color::kAmber);
        prev_x = px; prev_y = py;
    }

    // OOK pulse envelope box (y = 580..920)
    d->draw_text(16, 566, "LAST OOK CAPTURE PULSES:", color::kLightGray, color::kBlack, 2);
    const int px0 = 12, py0 = 602, pw = 544, ph = 260;
    d->draw_rect(px0, py0, pw, ph, color::kGrid);
    if (ctx_.subghz && ctx_.subghz->last_pulse_count() > 0) {
        size_t n = std::min<size_t>(ctx_.subghz->last_pulse_count(), 120);
        const int32_t* p = ctx_.subghz->last_pulses();
        int cx = px0 + 4;
        for (size_t i = 0; i < n && cx < px0 + pw - 6; ++i) {
            bool hi = p[i] > 0;
            int w = std::clamp<int>(std::abs(p[i]) / 120, 2, 24);
            int y = hi ? (py0 + 40) : (py0 + ph - 40);
            d->draw_hline(cx, y, w, hi ? color::kGreen : color::kDimGreen);
            if (i > 0) d->draw_vline(cx, py0 + 40, ph - 80, color::kDimGreen);
            cx += w;
        }
    } else {
        d->draw_text(28, 710, "Select CC1101 (F2) & press R / REC", color::kMidGray, color::kBlack, 2);
    }

    if (ctx_.subghz) {
        d->draw_text(16, 886, ctx_.subghz->last_status(), color::kAmber, color::kBlack, 2);
    }

    // Band preset buttons
    const char* bands[4] = {"315 MHz", "433.92", "868.35", "915.0"};
    int cw = (kW - 24) / 4;
    for (int i = 0; i < 4; ++i) {
        int bx = 12 + i * cw + 3;
        d->draw_rect(bx, 1002, cw - 6, 58, color::kCyan);
        d->draw_text(bx + 12, 1020, bands[i], color::kWhite, color::kBlack, 2);
    }

    d->draw_rect(16, 1074, kW - 32, 64, color::kRed);
    d->draw_text(120, 1094, "CAPTURE & SAVE .SUB", color::kRed, color::kBlack, 2);
}

void UiApp::draw_power_view() {
    auto* d = ctx_.display;
    d->draw_text(16, kBodyY + 12, "LIVE BATTERY & RAIL PROFILER", color::kCyan, color::kBlack, 2);

    BatteryTelemetry b = ctx_.power ? ctx_.power->telemetry() : BatteryTelemetry{};
    RailStatus r = ctx_.power ? ctx_.power->rails() : RailStatus{};

    char line[72];
    int y = kBodyY + 56;
    auto row = [&](const char* txt, uint16_t col) {
        d->draw_text(16, y, txt, col, color::kBlack, 2);
        y += 38;
    };

    snprintf(line, sizeof(line), "Voltage:   %u mV (min %u mV)",
             b.voltage_mv, ctx_.power ? ctx_.power->min_voltage_mv() : 0);
    row(line, color::kGreen);
    snprintf(line, sizeof(line), "Current:   %+d mA (avg %+d mA)", b.current_ma, b.avg_current_ma);
    row(line, color::kGreen);
    snprintf(line, sizeof(line), "Power:     %+ld mW (peak %u mA)",
             static_cast<long>(b.power_mw), ctx_.power ? ctx_.power->peak_discharge_ma() : 0);
    row(line, color::kAmber);
    snprintf(line, sizeof(line), "Battery:   %u%% (%u/%u mAh) %.1fC",
             b.soc_percent, b.remaining_mah, b.full_charge_mah, b.temp_c);
    row(line, color::kLightGray);

    y += 12;
    d->draw_hline(12, y, kW - 24, color::kGrid);
    y += 16;
    row("HARDWARE POWER GATES:", color::kCyan);
    row("  ESP32-C6 Wi-Fi/BLE : HARD OFF", color::kGreen);
    row("  Camera SGM38121    : HARD OFF", color::kGreen);
    row("  Ethernet + GPS     : HARD OFF", color::kGreen);
    snprintf(line, sizeof(line), "  Audio Amp (IO6)    : %s", r.audio_en ? "ON (UNMUTED)" : "OFF (0 mA)");
    row(line, r.audio_en ? color::kAmber : color::kGreen);
    snprintf(line, sizeof(line), "  Kbd T-MixRF Rail   : %s", r.kbd_t_mix_rf_en ? "ON" : "OFF (0 mA)");
    row(line, r.kbd_t_mix_rf_en ? color::kAmber : color::kGreen);
    snprintf(line, sizeof(line), "  Brownout Saves:%lu  XL Heals:%lu",
             static_cast<unsigned long>(r.brownout_saves), static_cast<unsigned long>(r.expander_heals));
    row(line, color::kLightGray);

    y += 12;
    d->draw_text(16, y, "V1.0 NOTE: USB-A SDR needs 5V on P4 USB-C.", color::kAmber, color::kBlack, 1);
    d->draw_text(16, y + 20, "Never loop keyboard 5V OUT into P4 USB-C!", color::kRed, color::kBlack, 1);

    int cw = (kW - 24) / 3;
    d->draw_rect(12, 1050, cw - 6, 76, color::kCyan);
    d->draw_text(22, 1076, "AMOLED BRI", color::kWhite, color::kBlack, 2);

    d->draw_rect(12 + cw, 1050, cw - 6, 76, color::kAmber);
    d->draw_text(22 + cw, 1076, "KBD LIGHT", color::kWhite, color::kBlack, 2);

    d->draw_rect(12 + 2 * cw, 1050, cw - 6, 76, color::kGreen);
    d->draw_text(22 + 2 * cw, 1076, "CLR SHIELD", color::kGreen, color::kBlack, 2);
}

void UiApp::draw_footer() {
    auto* d = ctx_.display;
    d->draw_hline(0, kFooterY, kW, color::kGrid);
    d->draw_text(12, kFooterY + 10, toast_, color::kLightGray, color::kBlack, 2);
    d->draw_text(12, kFooterY + 42, "Esc:OFF  F1-F5:Radio  1-5:Mode  M:Audio  B:Bri  R:Rec",
                 color::kMidGray, color::kBlack, 1);
}

void UiApp::render_frame() {
    if (!ctx_.display || !ctx_.display->is_ready()) return;

    // True-black AMOLED background = minimum pixel current!
    ctx_.display->clear(color::kBlack);
    draw_header();
    draw_radio_bar();
    draw_mode_tabs();

    switch (mode_) {
        case UiMode::kSpectrum: draw_spectrum_view(); break;
        case UiMode::kAdsb:     draw_adsb_view();     break;
        case UiMode::kDigital:  draw_digital_view();  break;
        case UiMode::kSubGhz:   draw_subghz_view();   break;
        case UiMode::kPower:    draw_power_view();    break;
    }

    draw_footer();
    ctx_.display->present();
}
