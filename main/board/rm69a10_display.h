#pragma once

#include "board/xl95x5.h"
#include "esp_err.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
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

// RM69A10 4.1" 568x1232 MIPI-DSI AMOLED driver with:
//  - True-black double-buffered PSRAM framebuffer (zero-current black pixels)
//  - Soft brightness ramping via DCS 0x51 to avoid inrush spikes on battery
//  - Re-init helper in case of expander glitch recovery
class Rm69a10Display {
public:
    esp_err_t init(Xl95x5* host_expander, uint8_t target_brightness);
    bool is_ready() const { return panel_ != nullptr && back_buf_ != nullptr; }

    // Brightness control (0..255) via DCS 0x51
    esp_err_t set_brightness(uint8_t brightness);
    esp_err_t ramp_brightness(uint8_t target, uint8_t step = 10, uint32_t step_ms = 12);
    uint8_t brightness() const { return brightness_; }

    // Sleep / display off for extreme power saving
    esp_err_t set_display_on(bool on);

    // Re-send RM69A10 vendor init sequence if expander healed a reset glitch
    esp_err_t reinit_panel_commands();

    // Direct 2D drawing into back buffer (portrait 568x1232)
    int width() const { return width_; }
    int height() const { return height_; }
    uint16_t* back_buffer() { return back_buf_; }

    void clear(uint16_t c = color::kBlack);
    void draw_pixel(int x, int y, uint16_t c);
    void fill_rect(int x, int y, int w, int h, uint16_t c);
    void draw_rect(int x, int y, int w, int h, uint16_t c);
    void draw_hline(int x, int y, int w, uint16_t c);
    void draw_vline(int x, int y, int h, uint16_t c);
    void draw_line(int x0, int y0, int x1, int y1, uint16_t c);
    void draw_char(int x, int y, char ch, uint16_t fg, uint16_t bg, int scale = 2, bool transparent_bg = true);
    void draw_text(int x, int y, const char* text, uint16_t fg, uint16_t bg = color::kBlack, int scale = 2, bool transparent_bg = true);

    // Present back buffer to MIPI-DSI panel (flushes cache & swaps/blits)
    esp_err_t present();

private:
    esp_err_t send_init_sequence();
    static bool IRAM_ATTR on_trans_done_cb(esp_lcd_panel_handle_t panel, esp_lcd_dpi_panel_event_data_t* edata, void* user_ctx);

    Xl95x5* expander_ = nullptr;
    esp_lcd_dsi_bus_handle_t dsi_bus_ = nullptr;
    esp_lcd_panel_io_handle_t dbi_io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    SemaphoreHandle_t trans_done_sem_ = nullptr;

    uint16_t* back_buf_ = nullptr;
    int width_ = 568;
    int height_ = 1232;
    uint8_t brightness_ = 0;
};
