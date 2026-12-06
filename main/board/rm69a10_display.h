#pragma once

#include "board/xl95x5.h"
#include "esp_err.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include <atomic>
#include <cstdint>

// RGB565 color helper (little-endian for ESP32-P4 DPI RGB565 framebuffer)
static constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return static_cast<uint16_t>(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

namespace color {
inline constexpr uint16_t kBlack      = rgb565(0, 0, 0);
inline constexpr uint16_t kDarkGray   = rgb565(22, 26, 30);
inline constexpr uint16_t kGrid       = rgb565(28, 42, 36);
inline constexpr uint16_t kMidGray    = rgb565(96, 108, 118);
inline constexpr uint16_t kLightGray  = rgb565(180, 192, 200);
inline constexpr uint16_t kWhite      = rgb565(235, 240, 245);
inline constexpr uint16_t kGreen      = rgb565(32, 230, 110);
inline constexpr uint16_t kDimGreen   = rgb565(16, 110, 56);
inline constexpr uint16_t kCyan       = rgb565(32, 210, 235);
inline constexpr uint16_t kAmber      = rgb565(245, 180, 32);
inline constexpr uint16_t kOrange     = rgb565(245, 110, 28);
inline constexpr uint16_t kRed        = rgb565(240, 48, 56);
inline constexpr uint16_t kBlue       = rgb565(48, 130, 245);
inline constexpr uint16_t kMagenta    = rgb565(210, 72, 230);
}  // namespace color

enum class DisplayRotation : uint8_t {
    kPortrait     = 0,  // 568 x 1232 (native)
    kLandscapeCw  = 1,  // 1232 x 568 (default when Keyboard is docked)
    kLandscapeCcw = 2,  // 1232 x 568 (flipped 180 deg)
};

// RM69A10 4.1" MIPI-DSI AMOLED driver:
//  - Zero-copy direct DPI framebuffer (lowest PSRAM bus current, zero DMA2D races)
//  - Rotation-aware drawing + touch coordinate mapping (Landscape & Portrait)
//  - Thread-safe deferred DBI commands (ONLY ui_loop touches MIPI-DSI!)
class Rm69a10Display {
public:
    esp_err_t init(Xl95x5* host_expander, uint8_t target_brightness, DisplayRotation rot = DisplayRotation::kPortrait);
    bool is_ready() const { return panel_ != nullptr && fb_ != nullptr; }

    void set_rotation(DisplayRotation rot) { rotation_ = rot; }
    DisplayRotation rotation() const { return rotation_; }
    bool is_landscape() const { return rotation_ != DisplayRotation::kPortrait; }

    // Logical dimensions (1232x568 in Landscape, 568x1232 in Portrait)
    int width() const { return is_landscape() ? native_h_ : native_w_; }
    int height() const { return is_landscape() ? native_w_ : native_h_; }

    // Map native portrait touch (px, py) to logical coordinates (lx, ly)
    void map_touch(int px, int py, int* lx, int* ly) const;

    // Direct DBI calls (MUST be called only from ui_loop / init thread!)
    esp_err_t set_brightness(uint8_t brightness);
    esp_err_t ramp_brightness(uint8_t target, uint8_t step = 10, uint32_t step_ms = 12);
    uint8_t brightness() const { return brightness_; }
    esp_err_t set_display_on(bool on);
    esp_err_t reinit_panel_commands();

    // Thread-safe requests callable from ANY task (e.g. PowerGovernor)
    void request_brightness(uint8_t brightness) { pending_brightness_.store(static_cast<int>(brightness)); }
    void request_reinit() { pending_reinit_.store(true); }
    void service_pending_commands();

    // Rotation-aware 2D drawing primitives into zero-copy DPI framebuffer
    void clear(uint16_t c = color::kBlack);
    void draw_pixel(int x, int y, uint16_t c);
    void fill_rect(int x, int y, int w, int h, uint16_t c);
    void draw_rect(int x, int y, int w, int h, uint16_t c);
    void draw_hline(int x, int y, int w, uint16_t c);
    void draw_vline(int x, int y, int h, uint16_t c);
    void draw_line(int x0, int y0, int x1, int y1, uint16_t c);
    void draw_char(int x, int y, char ch, uint16_t fg, uint16_t bg, int scale = 2, bool transparent_bg = true);
    void draw_text(int x, int y, const char* text, uint16_t fg, uint16_t bg = color::kBlack, int scale = 2, bool transparent_bg = true);

    // Flush CPU cache to PSRAM so DPI scanout picks up the new frame cleanly
    esp_err_t present();

private:
    inline uint32_t fb_index(int lx, int ly) const {
        if (rotation_ == DisplayRotation::kPortrait) {
            return static_cast<uint32_t>(ly) * native_w_ + lx;
        }
        if (rotation_ == DisplayRotation::kLandscapeCw) {
            return static_cast<uint32_t>(native_h_ - 1 - lx) * native_w_ + ly;
        }
        // kLandscapeCcw
        return static_cast<uint32_t>(lx) * native_w_ + (native_w_ - 1 - ly);
    }

    esp_err_t send_init_sequence();
    static bool IRAM_ATTR on_refresh_done_cb(esp_lcd_panel_handle_t panel,
                                             esp_lcd_dpi_panel_event_data_t* edata,
                                             void* user_ctx);

    Xl95x5* expander_ = nullptr;
    esp_lcd_dsi_bus_handle_t dsi_bus_ = nullptr;
    esp_lcd_panel_io_handle_t dbi_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    SemaphoreHandle_t vsync_sem_ = nullptr;

    uint16_t* fbs_[2] = {nullptr, nullptr};
    uint8_t back_idx_ = 1;
    uint16_t* fb_ = nullptr;
    int native_w_ = 568;
    int native_h_ = 1232;
    DisplayRotation rotation_ = DisplayRotation::kPortrait;
    uint8_t brightness_ = 0;

    std::atomic<int> pending_brightness_{-1};
    std::atomic<bool> pending_reinit_{false};
};
