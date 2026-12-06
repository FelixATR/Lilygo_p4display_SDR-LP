#include "board/rm69a10_display.h"
#include "board/p4_pins.h"
#include "ui/font8x12.h"

#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>
#include <cstdlib>
#include <cstring>

namespace {
constexpr const char* TAG = "rm69a10";

struct DcsInitCmd {
    uint8_t cmd;
    uint8_t data[4];
    uint8_t len;
    uint16_t delay_ms;
};

// Exact verified RM69A10 init sequence from LilyGO cpp_bus_driver (rm69a10.h)
constexpr DcsInitCmd kRm69a10Init[] = {
    {0xFE, {0xFD}, 1, 0},
    {0x80, {0xFC}, 1, 0},
    {0xFE, {0x00}, 1, 0},
    {0x2A, {0x00, 0x00, 0x02, 0x37}, 4, 0},  // Col 0..567
    {0x2B, {0x00, 0x00, 0x04, 0xCF}, 4, 0},  // Row 0..1231
    {0x31, {0x00, 0x03, 0x02, 0x34}, 4, 0},
    {0x30, {0x00, 0x00, 0x04, 0xCF}, 4, 0},
    {0x12, {0x00}, 1, 0},
    {0x35, {0x00}, 1, 0},                    // TE on
    {0x51, {0x00}, 1, 0},                    // Start at brightness 0 (zero inrush!)
    {0x11, {0x00}, 0, 120},                  // SLPOUT + 120 ms settle
    {0x29, {0x00}, 0, 20},                   // DISPON
};
}  // namespace

bool IRAM_ATTR Rm69a10Display::on_trans_done_cb(esp_lcd_panel_handle_t panel,
                                                esp_lcd_dpi_panel_event_data_t* edata,
                                                void* user_ctx) {
    (void)panel;
    (void)edata;
    auto* self = static_cast<Rm69a10Display*>(user_ctx);
    BaseType_t woken = pdFALSE;
    if (self && self->trans_done_sem_) {
        xSemaphoreGiveFromISR(self->trans_done_sem_, &woken);
    }
    return woken == pdTRUE;
}

esp_err_t Rm69a10Display::send_init_sequence() {
    if (!dbi_io_) return ESP_ERR_INVALID_STATE;
    for (const auto& c : kRm69a10Init) {
        esp_err_t err = esp_lcd_panel_io_tx_param(
            dbi_io_, c.cmd, c.len > 0 ? c.data : nullptr, c.len);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "DCS cmd 0x%02X failed: %s", c.cmd, esp_err_to_name(err));
            return err;
        }
        if (c.delay_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(c.delay_ms));
        }
    }
    brightness_ = 0;
    return ESP_OK;
}

esp_err_t Rm69a10Display::init(Xl95x5* host_expander, uint8_t target_brightness) {
    expander_ = host_expander;
    width_ = p4_pins::kDisplayWidth;
    height_ = p4_pins::kDisplayHeight;

    // Hardware reset via XL9535 IO2 (active LOW)
    if (expander_ && expander_->is_ready()) {
        expander_->config_output(p4_pins::kXlScreenRst, true);
        vTaskDelay(pdMS_TO_TICKS(10));
        expander_->write_pin(p4_pins::kXlScreenRst, false);
        vTaskDelay(pdMS_TO_TICKS(15));
        expander_->write_pin(p4_pins::kXlScreenRst, true);
        vTaskDelay(pdMS_TO_TICKS(120));
    }

    // 1. MIPI-DSI Bus (2 lanes, 1000 Mbps)
    esp_lcd_dsi_bus_config_t bus_cfg = {};
    bus_cfg.bus_id = 0;
    bus_cfg.num_data_lanes = p4_pins::kDisplayDsiLanes;
    bus_cfg.phy_clk_src = MIPI_DSI_PHY_CLK_SRC_DEFAULT;
    bus_cfg.lane_bit_rate_mbps = p4_pins::kDisplayLaneMbps;
    esp_err_t err = esp_lcd_new_dsi_bus(&bus_cfg, &dsi_bus_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_new_dsi_bus failed: %s", esp_err_to_name(err));
        return err;
    }

    // 2. DBI Command IO for DCS register writes
    esp_lcd_dbi_io_config_t dbi_cfg = {};
    dbi_cfg.virtual_channel = 0;
    dbi_cfg.lcd_cmd_bits = 8;
    dbi_cfg.lcd_param_bits = 8;
    err = esp_lcd_new_panel_io_dbi(dsi_bus_, &dbi_cfg, &dbi_io_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_new_panel_io_dbi failed: %s", esp_err_to_name(err));
        return err;
    }

    // Read panel chip ID (expected 0x01 for RM69A10)
    uint8_t chip_id = 0;
    if (esp_lcd_panel_io_rx_param(dbi_io_, 0xA1, &chip_id, 1) == ESP_OK) {
        ESP_LOGI(TAG, "RM69A10 chip ID: 0x%02X", chip_id);
    }

    // 3. DPI Video Panel (2 framebuffers in PSRAM, RGB565)
    esp_lcd_dpi_panel_config_t dpi_cfg = {};
    dpi_cfg.virtual_channel = 0;
    dpi_cfg.dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT;
    dpi_cfg.dpi_clock_freq_mhz = p4_pins::kDisplayDpiClkMhz;
    dpi_cfg.pixel_format = LCD_COLOR_PIXEL_FORMAT_RGB565;
    dpi_cfg.num_fbs = 2;
    dpi_cfg.video_timing.h_size = width_;
    dpi_cfg.video_timing.v_size = height_;
    dpi_cfg.video_timing.hsync_pulse_width = p4_pins::kDisplayHsync;
    dpi_cfg.video_timing.hsync_back_porch = p4_pins::kDisplayHbp;
    dpi_cfg.video_timing.hsync_front_porch = p4_pins::kDisplayHfp;
    dpi_cfg.video_timing.vsync_pulse_width = p4_pins::kDisplayVsync;
    dpi_cfg.video_timing.vsync_back_porch = p4_pins::kDisplayVbp;
    dpi_cfg.video_timing.vsync_front_porch = p4_pins::kDisplayVfp;
    dpi_cfg.flags.use_dma2d = true;

    err = esp_lcd_new_panel_dpi(dsi_bus_, &dpi_cfg, &panel_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_new_panel_dpi failed: %s", esp_err_to_name(err));
        return err;
    }

    // Synchronization semaphore so DMA2D frame copies never overlap
    trans_done_sem_ = xSemaphoreCreateBinary();
    if (trans_done_sem_) {
        xSemaphoreGive(trans_done_sem_);
        esp_lcd_dpi_panel_event_callbacks_t cbs = {};
        cbs.on_color_trans_done = on_trans_done_cb;
        esp_lcd_dpi_panel_register_event_callbacks(panel_, &cbs, this);
    }

    // Allocate aligned back buffer in PSRAM (~1.4 MB)
    const size_t fb_bytes = static_cast<size_t>(width_) * height_ * sizeof(uint16_t);
    back_buf_ = static_cast<uint16_t*>(
        heap_caps_aligned_alloc(128, fb_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!back_buf_) {
        ESP_LOGE(TAG, "Failed to allocate %u byte PSRAM back buffer", static_cast<unsigned>(fb_bytes));
        return ESP_ERR_NO_MEM;
    }

    // Clear to true black BEFORE turning panel on (0 AMOLED pixel current at bringup!)
    clear(color::kBlack);

    err = send_init_sequence();
    if (err != ESP_OK) return err;

    err = esp_lcd_panel_init(panel_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_panel_init failed: %s", esp_err_to_name(err));
        return err;
    }

    // Push initial black frame before ramping brightness
    present();
    vTaskDelay(pdMS_TO_TICKS(30));

    // Smoothly ramp AMOLED brightness to target (prevents inrush spike)
    ramp_brightness(target_brightness, 8, 12);

    ESP_LOGI(TAG, "RM69A10 4.1\" AMOLED (%dx%d) online at brightness %u/255",
             width_, height_, brightness_);
    return ESP_OK;
}

esp_err_t Rm69a10Display::reinit_panel_commands() {
    if (!dbi_io_) return ESP_ERR_INVALID_STATE;
    const uint8_t saved_brightness = brightness_;
    if (expander_ && expander_->is_ready()) {
        expander_->write_pin(p4_pins::kXlScreenRst, false);
        vTaskDelay(pdMS_TO_TICKS(10));
        expander_->write_pin(p4_pins::kXlScreenRst, true);
        vTaskDelay(pdMS_TO_TICKS(120));
    }
    esp_err_t err = send_init_sequence();
    if (err == ESP_OK) {
        ramp_brightness(saved_brightness, 12, 8);
    }
    return err;
}

esp_err_t Rm69a10Display::set_brightness(uint8_t brightness) {
    if (!dbi_io_) return ESP_ERR_INVALID_STATE;
    esp_err_t err = esp_lcd_panel_io_tx_param(dbi_io_, 0x51, &brightness, 1);
    if (err == ESP_OK) brightness_ = brightness;
    return err;
}

esp_err_t Rm69a10Display::ramp_brightness(uint8_t target, uint8_t step, uint32_t step_ms) {
    if (!dbi_io_) return ESP_ERR_INVALID_STATE;
    if (step == 0) step = 1;
    int cur = brightness_;
    while (cur != target) {
        if (cur < target) {
            cur = std::min<int>(target, cur + step);
        } else {
            cur = std::max<int>(target, cur - step);
        }
        esp_err_t err = set_brightness(static_cast<uint8_t>(cur));
        if (err != ESP_OK) return err;
        vTaskDelay(pdMS_TO_TICKS(step_ms));
    }
    return ESP_OK;
}

esp_err_t Rm69a10Display::set_display_on(bool on) {
    if (!dbi_io_) return ESP_ERR_INVALID_STATE;
    if (on) {
        esp_lcd_panel_io_tx_param(dbi_io_, 0x11, nullptr, 0);
        vTaskDelay(pdMS_TO_TICKS(120));
        return esp_lcd_panel_io_tx_param(dbi_io_, 0x29, nullptr, 0);
    } else {
        esp_lcd_panel_io_tx_param(dbi_io_, 0x28, nullptr, 0);
        return esp_lcd_panel_io_tx_param(dbi_io_, 0x10, nullptr, 0);
    }
}

void Rm69a10Display::clear(uint16_t c) {
    if (!back_buf_) return;
    if (c == 0) {
        std::memset(back_buf_, 0, static_cast<size_t>(width_) * height_ * sizeof(uint16_t));
    } else {
        const size_t total = static_cast<size_t>(width_) * height_;
        for (size_t i = 0; i < total; ++i) back_buf_[i] = c;
    }
}

void Rm69a10Display::draw_pixel(int x, int y, uint16_t c) {
    if (!back_buf_ || x < 0 || x >= width_ || y < 0 || y >= height_) return;
    back_buf_[y * width_ + x] = c;
}

void Rm69a10Display::fill_rect(int x, int y, int w, int h, uint16_t c) {
    if (!back_buf_ || w <= 0 || h <= 0) return;
    int x0 = std::max(0, x);
    int y0 = std::max(0, y);
    int x1 = std::min(width_, x + w);
    int y1 = std::min(height_, y + h);
    if (x0 >= x1 || y0 >= y1) return;

    const int rw = x1 - x0;
    for (int row = y0; row < y1; ++row) {
        uint16_t* dst = back_buf_ + row * width_ + x0;
        if (c == 0) {
            std::memset(dst, 0, static_cast<size_t>(rw) * sizeof(uint16_t));
        } else {
            for (int col = 0; col < rw; ++col) dst[col] = c;
        }
    }
}

void Rm69a10Display::draw_rect(int x, int y, int w, int h, uint16_t c) {
    if (w <= 0 || h <= 0) return;
    draw_hline(x, y, w, c);
    draw_hline(x, y + h - 1, w, c);
    draw_vline(x, y, h, c);
    draw_vline(x + w - 1, y, h, c);
}

void Rm69a10Display::draw_hline(int x, int y, int w, uint16_t c) {
    if (!back_buf_ || y < 0 || y >= height_ || w <= 0) return;
    int x0 = std::max(0, x);
    int x1 = std::min(width_, x + w);
    uint16_t* dst = back_buf_ + y * width_ + x0;
    for (int i = 0; i < x1 - x0; ++i) dst[i] = c;
}

void Rm69a10Display::draw_vline(int x, int y, int h, uint16_t c) {
    if (!back_buf_ || x < 0 || x >= width_ || h <= 0) return;
    int y0 = std::max(0, y);
    int y1 = std::min(height_, y + h);
    for (int row = y0; row < y1; ++row) {
        back_buf_[row * width_ + x] = c;
    }
}

void Rm69a10Display::draw_line(int x0, int y0, int x1, int y1, uint16_t c) {
    int dx = std::abs(x1 - x0);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = -std::abs(y1 - y0);
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    while (true) {
        draw_pixel(x0, y0, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void Rm69a10Display::draw_char(int x, int y, char ch, uint16_t fg, uint16_t bg, int scale, bool transparent_bg) {
    const uint8_t* glyph = font8x12_glyph(ch);
    if (!glyph || scale < 1) return;
    for (int row = 0; row < 12; ++row) {
        uint8_t bits = glyph[row];
        for (int col = 0; col < 8; ++col) {
            bool on = (bits & (0x80 >> col)) != 0;
            if (on) {
                if (scale == 1) {
                    draw_pixel(x + col, y + row, fg);
                } else {
                    fill_rect(x + col * scale, y + row * scale, scale, scale, fg);
                }
            } else if (!transparent_bg) {
                if (scale == 1) {
                    draw_pixel(x + col, y + row, bg);
                } else {
                    fill_rect(x + col * scale, y + row * scale, scale, scale, bg);
                }
            }
        }
    }
}

void Rm69a10Display::draw_text(int x, int y, const char* text, uint16_t fg, uint16_t bg, int scale, bool transparent_bg) {
    if (!text) return;
    int cx = x;
    int step = 8 * scale;
    while (*text) {
        if (*text == '\n') {
            cx = x;
            y += 12 * scale + 2;
        } else {
            draw_char(cx, y, *text, fg, bg, scale, transparent_bg);
            cx += step;
        }
        ++text;
    }
}

esp_err_t Rm69a10Display::present() {
    if (!panel_ || !back_buf_) return ESP_ERR_INVALID_STATE;
    if (trans_done_sem_) {
        if (xSemaphoreTake(trans_done_sem_, pdMS_TO_TICKS(100)) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
    }
    const size_t fb_bytes = static_cast<size_t>(width_) * height_ * sizeof(uint16_t);
    esp_cache_msync(back_buf_, fb_bytes, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    esp_err_t err = esp_lcd_panel_draw_bitmap(panel_, 0, 0, width_, height_, back_buf_);
    if (err != ESP_OK && trans_done_sem_) {
        xSemaphoreGive(trans_done_sem_);
    }
    return err;
}
