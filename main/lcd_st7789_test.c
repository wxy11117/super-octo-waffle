#include <stdint.h>
#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_lcd_io_spi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LCD_HOST SPI2_HOST

#define LCD_H_RES 320
#define LCD_V_RES 240
#define LCD_DRAW_LINES 40
#define LCD_PIXEL_CLOCK_HZ (20 * 1000 * 1000)

#define LCD_PIN_CS GPIO_NUM_1
#define LCD_PIN_DC GPIO_NUM_2
#define LCD_PIN_RST GPIO_NUM_42
#define LCD_PIN_MOSI GPIO_NUM_41
#define LCD_PIN_SCK GPIO_NUM_40

static const char *TAG = "LCD_TEST";

static uint16_t rgb565(uint8_t red, uint8_t green, uint8_t blue)
{
    return ((red & 0xF8) << 8) | ((green & 0xFC) << 3) | (blue >> 3);
}

static void lcd_fill_screen(esp_lcd_panel_handle_t panel, uint16_t color)
{
    const int line_pixels = LCD_H_RES * LCD_DRAW_LINES;
    uint16_t *buffer = heap_caps_malloc(line_pixels * sizeof(uint16_t), MALLOC_CAP_DMA);
    ESP_ERROR_CHECK(buffer ? ESP_OK : ESP_ERR_NO_MEM);

    for (int i = 0; i < line_pixels; i++) {
        buffer[i] = color;
    }

    for (int y = 0; y < LCD_V_RES; y += LCD_DRAW_LINES) {
        int lines = LCD_DRAW_LINES;
        if (y + lines > LCD_V_RES) {
            lines = LCD_V_RES - y;
        }
        ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel, 0, y, LCD_H_RES, y + lines, buffer));
    }

    free(buffer);
}

static void lcd_draw_color_bars(esp_lcd_panel_handle_t panel)
{
    const uint16_t colors[] = {
        rgb565(255, 0, 0),
        rgb565(0, 255, 0),
        rgb565(0, 0, 255),
        rgb565(255, 255, 0),
        rgb565(0, 255, 255),
        rgb565(255, 0, 255),
        rgb565(255, 255, 255),
        rgb565(0, 0, 0),
    };
    const int bar_count = sizeof(colors) / sizeof(colors[0]);
    const int bar_width = LCD_H_RES / bar_count;

    for (int i = 0; i < bar_count; i++) {
        int x_start = i * bar_width;
        int x_end = (i == bar_count - 1) ? LCD_H_RES : x_start + bar_width;
        int pixels = (x_end - x_start) * LCD_V_RES;
        uint16_t *buffer = heap_caps_malloc(pixels * sizeof(uint16_t), MALLOC_CAP_DMA);
        ESP_ERROR_CHECK(buffer ? ESP_OK : ESP_ERR_NO_MEM);

        for (int p = 0; p < pixels; p++) {
            buffer[p] = colors[i];
        }

        ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel, x_start, 0, x_end, LCD_V_RES, buffer));
        free(buffer);
    }
}

static esp_lcd_panel_handle_t lcd_init(void)
{
    ESP_LOGI(TAG, "Initialize SPI bus");
    spi_bus_config_t bus_config = {
        .sclk_io_num = LCD_PIN_SCK,
        .mosi_io_num = LCD_PIN_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_H_RES * LCD_DRAW_LINES * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus_config, SPI_DMA_CH_AUTO));

    ESP_LOGI(TAG, "Create LCD panel IO");
    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_spi_config_t io_config = {
        .cs_gpio_num = LCD_PIN_CS,
        .dc_gpio_num = LCD_PIN_DC,
        .spi_mode = 0,
        .pclk_hz = LCD_PIXEL_CLOCK_HZ,
        .trans_queue_depth = 10,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &io_config, &io_handle));

    ESP_LOGI(TAG, "Install ST7789 driver");
    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = LCD_PIN_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .data_endian = LCD_RGB_DATA_ENDIAN_LITTLE,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &panel_config, &panel_handle));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, false));
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel_handle, true));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, true, false));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    return panel_handle;
}

void app_main(void)
{
    esp_lcd_panel_handle_t panel = lcd_init();

    const uint16_t screens[] = {
        rgb565(255, 0, 0),
        rgb565(0, 255, 0),
        rgb565(0, 0, 255),
        rgb565(255, 255, 255),
        rgb565(0, 0, 0),
    };
    const int screen_count = sizeof(screens) / sizeof(screens[0]);

    while (1) {
        for (int i = 0; i < screen_count; i++) {
            lcd_fill_screen(panel, screens[i]);
            vTaskDelay(pdMS_TO_TICKS(800));
        }

        lcd_draw_color_bars(panel);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
