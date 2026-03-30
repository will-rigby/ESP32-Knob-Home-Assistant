#include "knob_display.h"
#include <Adafruit_GFX.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_lcd_panel_interface.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_commands.h"
#include "esp_lcd_sh8601.h"
#include "lcd_bl_pwm_bsp.h"
#include "lcd_config.h"
#include "sh8601_init.h"

namespace {

constexpr int kDisplayWidth = EXAMPLE_LCD_H_RES;
constexpr int kDisplayHeight = EXAMPLE_LCD_V_RES;
constexpr spi_host_device_t kLcdHost = SPI2_HOST;
constexpr int kPanelClockHz = 60 * 1000 * 1000;

class PsramCanvas16 : public GFXcanvas16 {
public:
    PsramCanvas16(uint16_t w, uint16_t h)
        : GFXcanvas16(w, h, false)
    {
        const size_t bufferBytes = static_cast<size_t>(w) * static_cast<size_t>(h) * sizeof(uint16_t);
        buffer = static_cast<uint16_t *>(heap_caps_malloc(bufferBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (buffer != nullptr) {
            memset(buffer, 0, bufferBytes);
        }
        buffer_owned = false;
    }

    ~PsramCanvas16()
    {
        if (buffer != nullptr) {
            heap_caps_free(buffer);
            buffer = nullptr;
        }
    }
};

esp_lcd_panel_handle_t gPanelHandle = nullptr;
esp_lcd_panel_io_handle_t gPanelIoHandle = nullptr;
PsramCanvas16 *gCanvas = nullptr;
SemaphoreHandle_t gFlushDone = nullptr;
bool gDisplayReady = false;
uint8_t gBacklightPercent = 100;

// Signals that the panel DMA transfer has completed so the next frame can start.
bool onColorTransferDone(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t *, void *user_ctx)
{
    BaseType_t highTaskWoken = pdFALSE;
    SemaphoreHandle_t flushDone = static_cast<SemaphoreHandle_t>(user_ctx);
    if (flushDone != nullptr) {
        xSemaphoreGiveFromISR(flushDone, &highTaskWoken);
    }
    return highTaskWoken == pdTRUE;
}

// Flushes the full PSRAM canvas to the panel and waits for the transfer to finish.
bool flushCanvas()
{
    if (!gDisplayReady || gCanvas == nullptr || gFlushDone == nullptr) {
        return false;
    }

    xSemaphoreTake(gFlushDone, 0);
    gCanvas->byteSwap();
    if (esp_lcd_panel_draw_bitmap(gPanelHandle, 0, 0, kDisplayWidth, kDisplayHeight, gCanvas->getBuffer()) != ESP_OK) {
        gCanvas->byteSwap();
        return false;
    }
    const bool flushOk = xSemaphoreTake(gFlushDone, pdMS_TO_TICKS(250)) == pdTRUE;
    gCanvas->byteSwap();
    return flushOk;
}

}  // namespace

// Initializes the SH8601 panel, QSPI bus, framebuffer, and backlight PWM.
bool knob_display_begin()
{
    if (gDisplayReady) {
        return true;
    }

    if (gCanvas == nullptr) {
        gCanvas = new PsramCanvas16(kDisplayWidth, kDisplayHeight);
        if (gCanvas == nullptr || gCanvas->getBuffer() == nullptr) {
            delete gCanvas;
            gCanvas = nullptr;
            return false;
        }
    }

    if (gFlushDone == nullptr) {
        gFlushDone = xSemaphoreCreateBinary();
        if (gFlushDone == nullptr) {
            return false;
        }
    }

    spi_bus_config_t buscfg = {};
    buscfg.sclk_io_num = EXAMPLE_PIN_NUM_LCD_PCLK;
    buscfg.data0_io_num = EXAMPLE_PIN_NUM_LCD_DATA0;
    buscfg.data1_io_num = EXAMPLE_PIN_NUM_LCD_DATA1;
    buscfg.data2_io_num = EXAMPLE_PIN_NUM_LCD_DATA2;
    buscfg.data3_io_num = EXAMPLE_PIN_NUM_LCD_DATA3;
    buscfg.max_transfer_sz = EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES * LCD_BIT_PER_PIXEL / 8;

    if (spi_bus_initialize(kLcdHost, &buscfg, SPI_DMA_CH_AUTO) != ESP_OK) {
        return false;
    }

    esp_lcd_panel_io_spi_config_t io_config = {};
    io_config.cs_gpio_num = EXAMPLE_PIN_NUM_LCD_CS;
    io_config.dc_gpio_num = -1;
    io_config.spi_mode = 0;
    io_config.pclk_hz = kPanelClockHz;
    io_config.trans_queue_depth = 1;
    io_config.on_color_trans_done = onColorTransferDone;
    io_config.user_ctx = gFlushDone;
    io_config.lcd_cmd_bits = 32;
    io_config.lcd_param_bits = 8;
    io_config.flags.quad_mode = true;
    if (esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)kLcdHost, &io_config, &gPanelIoHandle) != ESP_OK) {
        return false;
    }

    sh8601_vendor_config_t vendor_config = {};
    vendor_config.init_cmds = g_sh8601_init_cmds;
    vendor_config.init_cmds_size = static_cast<uint16_t>(g_sh8601_init_cmd_count);
    vendor_config.flags.use_qspi_interface = 1;

    esp_lcd_panel_dev_config_t panel_config = {};
    panel_config.reset_gpio_num = EXAMPLE_PIN_NUM_LCD_RST;
    panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    panel_config.bits_per_pixel = LCD_BIT_PER_PIXEL;
    panel_config.vendor_config = &vendor_config;

    if (esp_lcd_new_panel_sh8601(gPanelIoHandle, &panel_config, &gPanelHandle) != ESP_OK) {
        return false;
    }
    if (esp_lcd_panel_reset(gPanelHandle) != ESP_OK) {
        return false;
    }
    if (esp_lcd_panel_init(gPanelHandle) != ESP_OK) {
        return false;
    }
    if (esp_lcd_panel_disp_on_off(gPanelHandle, true) != ESP_OK) {
        return false;
    }

    const uint8_t clampedBacklight = static_cast<uint8_t>(constrain(gBacklightPercent, 0, 100));
    const uint16_t initialDuty = static_cast<uint16_t>((static_cast<uint32_t>(clampedBacklight) * LCD_PWM_MODE_255 + 50) / 100);
    lcd_bl_pwm_bsp_init(initialDuty);
    gDisplayReady = true;
    gCanvas->fillScreen(KNOB_DISPLAY_COLOR_BLACK);
    if (!flushCanvas()) {
        gDisplayReady = false;
        return false;
    }
    return true;
}

// Returns true once the panel and framebuffer are ready for drawing.
bool knob_display_ready()
{
    return gDisplayReady;
}

// Returns the shared off-screen canvas used by the render task.
Adafruit_GFX &knob_display_canvas()
{
    return *gCanvas;
}

// Copies a small RGB565 bitmap directly into the shared framebuffer with clipping.
bool knob_display_blit_rgb565(int16_t x, int16_t y, uint16_t width, uint16_t height, const uint16_t *pixels)
{
    if (!gDisplayReady || gCanvas == nullptr || pixels == nullptr || width == 0 || height == 0) {
        return false;
    }

    if (x >= kDisplayWidth || y >= kDisplayHeight || (x + width) <= 0 || (y + height) <= 0) {
        return true;
    }

    uint16_t *dest = gCanvas->getBuffer();
    if (dest == nullptr) {
        return false;
    }

    int16_t srcX = 0;
    int16_t srcY = 0;
    int16_t copyWidth = static_cast<int16_t>(width);
    int16_t copyHeight = static_cast<int16_t>(height);

    if (x < 0) {
        srcX = -x;
        copyWidth += x;
        x = 0;
    }
    if (y < 0) {
        srcY = -y;
        copyHeight += y;
        y = 0;
    }
    if ((x + copyWidth) > kDisplayWidth) {
        copyWidth = kDisplayWidth - x;
    }
    if ((y + copyHeight) > kDisplayHeight) {
        copyHeight = kDisplayHeight - y;
    }
    if (copyWidth <= 0 || copyHeight <= 0) {
        return true;
    }

    for (int16_t row = 0; row < copyHeight; ++row) {
        uint16_t *destRow = dest + (static_cast<size_t>(y + row) * kDisplayWidth) + x;
        const uint16_t *srcRow = pixels + (static_cast<size_t>(srcY + row) * width) + srcX;
        memcpy(destRow, srcRow, static_cast<size_t>(copyWidth) * sizeof(uint16_t));
    }

    return true;
}

// Flushes the current off-screen canvas contents to the physical panel.
void knob_display_flush()
{
    (void)flushCanvas();
}

// Converts a percentage into PWM duty and updates the display backlight.
void knob_display_set_backlight_percent(uint8_t percent)
{
    gBacklightPercent = percent;
    if (!gDisplayReady) {
        return;
    }

    const uint8_t clamped = static_cast<uint8_t>(constrain(percent, 0, 100));
    const uint16_t duty = static_cast<uint16_t>((static_cast<uint32_t>(clamped) * LCD_PWM_MODE_255 + 50) / 100);
    setUpdutySubdivide(duty);
}
