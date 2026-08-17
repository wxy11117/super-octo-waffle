#include "radar_lcd.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_lcd_io_spi.h"
#include "esp_lcd_ili9341.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"

#define LCD_HOST SPI2_HOST

// LCD 实际按横屏使用：320x240。
#define LCD_H_RES 320
#define LCD_V_RES 240

// LCD_DRAW_LINES 用于 SPI 最大传输尺寸，LCD_RENDER_LINES 是实际分块渲染高度。
#define LCD_DRAW_LINES 40
#define LCD_RENDER_LINES 16
#define LCD_PIXEL_CLOCK_HZ (20 * 1000 * 1000)

// ILI9341 屏幕引脚，对应当前接线：CS=1, DC=2, RST=42, MOSI=41, SCK=40。
#define LCD_PIN_CS GPIO_NUM_1
#define LCD_PIN_DC GPIO_NUM_2
#define LCD_PIN_RST GPIO_NUM_42
#define LCD_PIN_MOSI GPIO_NUM_41
#define LCD_PIN_SCK GPIO_NUM_40

// 雷达显示范围：最大 50cm，下半圆原点在屏幕底部稍微上移。
#define RADAR_MAX_DISTANCE_CM 50.0f
#define RADAR_CENTER_X (LCD_H_RES / 2)
#define RADAR_BOTTOM_MARGIN 16
#define RADAR_CENTER_Y (LCD_V_RES - RADAR_BOTTOM_MARGIN)
#define RADAR_RADIUS 158
#define RADAR_PI 3.14159265358979323846f
#define RADAR_TARGET_ANGLE_COUNT 181

// 余辉参数：不保存历史线条，而是按当前角度实时生成绿色扇形尾迹。
#define RADAR_AFTERGLOW_MAX 125
#define RADAR_AFTERGLOW_TRAIL_DEGREE 45.0f

// 扫描线接近 0°/180° 时不画，避免底部基线出现重复残影。
#define RADAR_SCAN_EDGE_SKIP_DEGREE 5

// 小于 8cm 的读数容易是舵机支架/传感器自身杂波，直接不显示。
#define RADAR_MIN_TARGET_DISTANCE_CM 8.0f
#define RADAR_TARGET_DOT_SIZE 5

static const char *TAG = "RADAR_LCD";
static esp_lcd_panel_handle_t s_panel;

// 每个角度最多保存一个红点目标，角度范围 0~180。
static float s_target_distance[RADAR_TARGET_ANGLE_COUNT];
static bool s_target_valid[RADAR_TARGET_ANGLE_COUNT];

// 固定表盘网格缓存。初始化时生成，后续每帧直接叠加，减少重复计算。
static uint8_t s_grid_overlay[LCD_H_RES * LCD_V_RES];

// 分块渲染缓冲区，放在 DMA 可访问内存里给 LCD SPI 发送。
static uint16_t *s_render_buffer;
static int s_render_y_start;

// 用于判断扫描方向，余辉要显示在扫描线后方。
static int s_last_angle = -1;
static int s_scan_direction = 1;

// 把 8bit RGB 转成 ILI9341 使用的 RGB565 像素格式。
static uint16_t rgb565(uint8_t red, uint8_t green, uint8_t blue)
{
    return ((red & 0xF8) << 8) | ((green & 0xFC) << 3) | (blue >> 3);
}

static float degree_to_radian(int angle)
{
    return (float)angle * RADAR_PI / 180.0f;
}

// 极坐标转屏幕 X 坐标。这里保持 0° 在右侧，180° 在左侧。
static int radar_x_from_angle_distance(int angle, float distance_cm)
{
    float radian = degree_to_radian(180 - angle);
    float radius = (distance_cm / RADAR_MAX_DISTANCE_CM) * RADAR_RADIUS;

    return RADAR_CENTER_X - (int)(cosf(radian) * radius);
}

// 极坐标转屏幕 Y 坐标。屏幕 Y 向下增加，所以这里要从中心点向上减。
static int radar_y_from_angle_distance(int angle, float distance_cm)
{
    float radian = degree_to_radian(180 - angle);
    float radius = (distance_cm / RADAR_MAX_DISTANCE_CM) * RADAR_RADIUS;

    return RADAR_CENTER_Y - (int)(sinf(radian) * radius);
}

// 判断某个像素是否在雷达上半圆显示区域内。
static bool radar_point_in_view(int x, int y)
{
    int dx = x - RADAR_CENTER_X;
    int dy = RADAR_CENTER_Y - y;

    return y <= RADAR_CENTER_Y && (dx * dx + dy * dy) <= RADAR_RADIUS * RADAR_RADIUS;
}

static const uint8_t *get_digit_glyph(char ch);

// 设置当前分块缓冲中的一个像素；不在当前分块内则忽略。
static void render_set_pixel(int x, int y, uint16_t color)
{
    if (x < 0 || x >= LCD_H_RES || y > RADAR_CENTER_Y ||
        y < s_render_y_start || y >= s_render_y_start + LCD_RENDER_LINES) {
        return;
    }

    int local_y = y - s_render_y_start;
    s_render_buffer[local_y * LCD_H_RES + x] = color;
}

// 绘制一个方形点，用于扫描线加粗、红点目标等。
static void render_draw_dot(int x, int y, int size, uint16_t color)
{
    int half = size / 2;

    for (int py = y - half; py <= y + half; py++) {
        for (int px = x - half; px <= x + half; px++) {
            render_set_pixel(px, py, color);
        }
    }
}

// Bresenham 画线算法，配合 render_draw_dot 实现不同粗细的线。
static void render_draw_line(int x0, int y0, int x1, int y1, uint16_t color, int thickness)
{
    int dx = abs(x1 - x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0);
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (1) {
        render_draw_dot(x0, y0, thickness, color);

        if (x0 == x1 && y0 == y1) {
            break;
        }

        int err2 = 2 * err;
        if (err2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (err2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static int number_pixel_width(int value, int scale)
{
    int digits = 1;

    if (value >= 100) {
        digits = 3;
    } else if (value >= 10) {
        digits = 2;
    }

    return (digits * 3 + (digits - 1)) * scale;
}

// 3x5 小数字字模，专门用于雷达表盘上的角度/距离标注。
static const uint8_t *get_digit_glyph(char ch)
{
    static const uint8_t digits[10][3] = {
        {0x1F, 0x11, 0x1F},
        {0x00, 0x1F, 0x00},
        {0x1D, 0x15, 0x17},
        {0x15, 0x15, 0x1F},
        {0x07, 0x04, 0x1F},
        {0x17, 0x15, 0x1D},
        {0x1F, 0x15, 0x1D},
        {0x01, 0x01, 0x1F},
        {0x1F, 0x15, 0x1F},
        {0x17, 0x15, 0x1F},
    };

    if (ch < '0' || ch > '9') {
        return NULL;
    }

    return digits[ch - '0'];
}

// 表盘网格按亮度等级存储，这里把等级转成实际颜色。
static uint16_t grid_color_from_level(uint8_t level)
{
    switch (level) {
    case 1:
        return rgb565(0, 42, 12);
    case 2:
        return rgb565(0, 82, 24);
    case 3:
        return rgb565(0, 132, 38);
    case 4:
        return rgb565(90, 230, 58);
    case 5:
        return rgb565(145, 255, 75);
    default:
        return 0;
    }
}

// 写入固定网格层，level 越高显示越亮。
static void grid_overlay_set_pixel(int x, int y, uint8_t level)
{
    if (x < 0 || x >= LCD_H_RES || y < 0 || y >= LCD_V_RES || !radar_point_in_view(x, y)) {
        return;
    }

    uint8_t *pixel = &s_grid_overlay[y * LCD_H_RES + x];
    if (*pixel < level) {
        *pixel = level;
    }
}

// 在固定网格层上画点。
static void grid_overlay_draw_dot(int x, int y, int size, uint8_t level)
{
    int half = size / 2;

    for (int py = y - half; py <= y + half; py++) {
        for (int px = x - half; px <= x + half; px++) {
            grid_overlay_set_pixel(px, py, level);
        }
    }
}

// 在固定网格层上画线，初始化表盘时使用。
static void grid_overlay_draw_line(int x0, int y0, int x1, int y1, int thickness, uint8_t level)
{
    int dx = abs(x1 - x0);
    int sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0);
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    while (1) {
        grid_overlay_draw_dot(x0, y0, thickness, level);

        if (x0 == x1 && y0 == y1) {
            break;
        }

        int err2 = 2 * err;
        if (err2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (err2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

// 在固定网格层上画单个数字。
static void grid_overlay_draw_digit(int x, int y, char ch, uint8_t level, int scale)
{
    const uint8_t *glyph = get_digit_glyph(ch);
    if (!glyph) {
        return;
    }

    for (int col = 0; col < 3; col++) {
        for (int row = 0; row < 5; row++) {
            if (glyph[col] & (1 << row)) {
                for (int yy = 0; yy < scale; yy++) {
                    for (int xx = 0; xx < scale; xx++) {
                        grid_overlay_set_pixel(x + col * scale + xx, y + row * scale + yy, level);
                    }
                }
            }
        }
    }
}

// 在固定网格层上画整数。
static void grid_overlay_draw_number(int x, int y, int value, uint8_t level, int scale)
{
    char text[4] = {0};

    if (value >= 100) {
        text[0] = '0' + (value / 100);
        text[1] = '0' + ((value / 10) % 10);
        text[2] = '0' + (value % 10);
    } else if (value >= 10) {
        text[0] = '0' + (value / 10);
        text[1] = '0' + (value % 10);
    } else {
        text[0] = '0' + value;
    }

    for (int i = 0; text[i]; i++) {
        grid_overlay_draw_digit(x + i * 4 * scale, y, text[i], level, scale);
    }
}

// 居中绘制数字，并做边缘限制，避免数字画出屏幕。
static void grid_overlay_draw_number_centered(int x, int y, int value, uint8_t level, int scale)
{
    int width = number_pixel_width(value, scale);
    int draw_x = x - width / 2;

    if (draw_x < 2) {
        draw_x = 2;
    } else if (draw_x + width >= LCD_H_RES - 2) {
        draw_x = LCD_H_RES - width - 2;
    }

    if (y < 2) {
        y = 2;
    } else if (y > LCD_V_RES - 12) {
        y = LCD_V_RES - 12;
    }

    grid_overlay_draw_number(draw_x, y, value, level, scale);
}

// 预生成固定表盘：圆弧、角度线、外圈刻度、角度数字和距离数字。
static void radar_lcd_build_grid_overlay(void)
{
    for (int i = 0; i < LCD_H_RES * LCD_V_RES; i++) {
        s_grid_overlay[i] = 0;
    }

    for (int y = 0; y < LCD_V_RES; y++) {
        for (int x = 0; x < LCD_H_RES; x++) {
            int dx = x - RADAR_CENTER_X;
            int dy = RADAR_CENTER_Y - y;

            if (dy < 0) {
                continue;
            }

            float radius = sqrtf((float)(dx * dx + dy * dy));
            if (radius > RADAR_RADIUS) {
                continue;
            }

            float angle = atan2f((float)dy, (float)dx) * 180.0f / RADAR_PI;
            if (angle < 0.0f || angle > 180.0f) {
                continue;
            }

            uint8_t level = 0;

            // 外圈弧线。
            if (fabsf(radius - RADAR_RADIUS) <= 0.8f) {
                level = 4;
            }

            // 距离圆弧：10cm、20cm、30cm、40cm、50cm。
            for (int distance_cm = 10; distance_cm <= (int)RADAR_MAX_DISTANCE_CM; distance_cm += 10) {
                float ring_radius = ((float)distance_cm / RADAR_MAX_DISTANCE_CM) * RADAR_RADIUS;
                if (fabsf(radius - ring_radius) <= 0.55f && level < 2) {
                    level = 2;
                }
            }

            // 每 10° 一条角度辅助线，30° 倍数更亮。
            float nearest_ten = roundf(angle / 10.0f) * 10.0f;
            if (fabsf(angle - nearest_ten) <= 0.32f) {
                uint8_t line_level = ((int)nearest_ten % 30 == 0) ? 3 : 1;
                if (level < line_level) {
                    level = line_level;
                }
            }

            if (level > 0) {
                grid_overlay_set_pixel(x, y, level);
            }
        }
    }

    grid_overlay_draw_line(RADAR_CENTER_X - RADAR_RADIUS, RADAR_CENTER_Y,
                           RADAR_CENTER_X + RADAR_RADIUS, RADAR_CENTER_Y,
                           1, 4);
    grid_overlay_draw_dot(RADAR_CENTER_X, RADAR_CENTER_Y, 3, 4);

    // 外圈小刻度，每 5° 一格，30° 倍数加粗。
    for (int angle = 0; angle <= 180; angle += 5) {
        float inner_distance = 49.2f;
        uint8_t level = 3;

        if (angle % 30 == 0) {
            inner_distance = 45.5f;
            level = 4;
        } else if (angle % 10 == 0) {
            inner_distance = 47.0f;
        }

        int x0 = radar_x_from_angle_distance(angle, inner_distance);
        int y0 = radar_y_from_angle_distance(angle, inner_distance);
        int x1 = radar_x_from_angle_distance(angle, RADAR_MAX_DISTANCE_CM);
        int y1 = radar_y_from_angle_distance(angle, RADAR_MAX_DISTANCE_CM);
        grid_overlay_draw_line(x0, y0, x1, y1, (angle % 30 == 0) ? 2 : 1, level);
    }

    // 角度数字：0°/180° 太靠底边，所以只显示 30°~150°。
    for (int angle = 30; angle <= 150; angle += 30) {
        int x = radar_x_from_angle_distance(angle, 43.0f);
        int y = radar_y_from_angle_distance(angle, 43.0f);
        grid_overlay_draw_number_centered(x, y - 6, angle, 5, 2);
    }

    // 中轴距离数字：10/20/30/40cm。
    for (int distance_cm = 10; distance_cm <= 40; distance_cm += 10) {
        int x = radar_x_from_angle_distance(90, (float)distance_cm);
        int y = radar_y_from_angle_distance(90, (float)distance_cm);
        grid_overlay_draw_number_centered(x + 16, y - 4, distance_cm, 3, 1);
    }
}

// 清空所有红点目标；扫描到端点或换向时会调用。
static void radar_lcd_clear_targets(void)
{
    for (int i = 0; i < RADAR_TARGET_ANGLE_COUNT; i++) {
        s_target_distance[i] = 0.0f;
        s_target_valid[i] = false;
    }
}

// 计算某个像素当前应该有多亮的余辉。
// 这样做不会留下历史斜线阶梯，比保存线条再衰减更干净。
static uint8_t radar_lcd_afterglow_at_pixel(int x, int y, int angle)
{
    int dx = x - RADAR_CENTER_X;
    int dy = RADAR_CENTER_Y - y;

    if (dy < 0) {
        return 0;
    }

    float radius = sqrtf((float)(dx * dx + dy * dy));
    if (radius > RADAR_RADIUS || radius < 5.0f) {
        return 0;
    }

    float pixel_angle = atan2f((float)dy, (float)dx) * 180.0f / RADAR_PI;
    if (pixel_angle < 0.0f || pixel_angle > 180.0f) {
        return 0;
    }

    // 根据扫描方向，只显示扫描线后方 RADAR_AFTERGLOW_TRAIL_DEGREE 范围内的尾迹。
    float age = s_scan_direction >= 0 ? (float)angle - pixel_angle : pixel_angle - (float)angle;
    if (age < 0.0f || age > RADAR_AFTERGLOW_TRAIL_DEGREE) {
        return 0;
    }

    float angle_fade = 1.0f - age / RADAR_AFTERGLOW_TRAIL_DEGREE;
    float radial_fade = 0.35f + 0.65f * (radius / (float)RADAR_RADIUS);
    float glow = (float)RADAR_AFTERGLOW_MAX * angle_fade * radial_fade;

    if (glow < 0.0f) {
        return 0;
    }
    if (glow > 255.0f) {
        return 255;
    }

    return (uint8_t)glow;
}

// 绘制当前保存的红点目标。
static void radar_lcd_draw_targets(void)
{
    const uint16_t target_color = rgb565(255, 0, 0);

    for (int angle = 0; angle <= 180; angle++) {
        if (!s_target_valid[angle]) {
            continue;
        }

        float distance_cm = s_target_distance[angle];
        if (distance_cm < RADAR_MIN_TARGET_DISTANCE_CM || distance_cm > RADAR_MAX_DISTANCE_CM) {
            continue;
        }

        int x = radar_x_from_angle_distance(angle, distance_cm);
        int y = radar_y_from_angle_distance(angle, distance_cm);
        render_draw_dot(x, y, RADAR_TARGET_DOT_SIZE, target_color);
    }
}

// 绘制完整一帧雷达画面：背景/余辉/表盘/红点/当前扫描线。
static void radar_lcd_draw_frame(int angle)
{
    for (int y = 0; y < LCD_V_RES; y += LCD_RENDER_LINES) {
        int render_lines = LCD_RENDER_LINES;
        if (y + render_lines > LCD_V_RES) {
            render_lines = LCD_V_RES - y;
        }

        s_render_y_start = y;

        // 先生成当前分块的背景：黑底 + 余辉 + 固定表盘。
        for (int row = 0; row < render_lines; row++) {
            int py = y + row;
            for (int x = 0; x < LCD_H_RES; x++) {
                if (radar_point_in_view(x, py)) {
                    uint8_t grid_level = s_grid_overlay[py * LCD_H_RES + x];
                    uint8_t glow = radar_lcd_afterglow_at_pixel(x, py, angle);
                    s_render_buffer[row * LCD_H_RES + x] = grid_level ? grid_color_from_level(grid_level) : rgb565(0, glow, glow / 5);
                } else {
                    s_render_buffer[row * LCD_H_RES + x] = rgb565(0, 0, 0);
                }
            }
        }

        radar_lcd_draw_targets();

        // 当前扫描线单独高亮显示。
        if (angle >= RADAR_SCAN_EDGE_SKIP_DEGREE && angle <= 180 - RADAR_SCAN_EDGE_SKIP_DEGREE) {
            int sweep_x = radar_x_from_angle_distance(angle, RADAR_MAX_DISTANCE_CM);
            int sweep_y = radar_y_from_angle_distance(angle, RADAR_MAX_DISTANCE_CM);
            render_draw_line(RADAR_CENTER_X, RADAR_CENTER_Y, sweep_x, sweep_y, rgb565(0, 255, 80), 3);
        }

        ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(s_panel, 0, y, LCD_H_RES, y + render_lines, s_render_buffer));
    }
}

// 初始化 ILI9341 LCD、分配 DMA 缓冲区，并生成第一帧表盘。
void radar_lcd_init(void)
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

    ESP_LOGI(TAG, "Install ILI9341 driver");
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = LCD_PIN_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .data_endian = LCD_RGB_DATA_ENDIAN_BIG,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(io_handle, &panel_config, &s_panel));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));

    // 以下三个参数是按当前这块屏实际效果校准过的方向/颜色设置。
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(s_panel, false));
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(s_panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(s_panel, true, false));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));

    s_render_buffer = heap_caps_malloc(LCD_H_RES * LCD_RENDER_LINES * sizeof(uint16_t), MALLOC_CAP_DMA);
    ESP_ERROR_CHECK(s_render_buffer ? ESP_OK : ESP_ERR_NO_MEM);

    radar_lcd_clear_targets();
    radar_lcd_build_grid_overlay();
    radar_lcd_draw_frame(0);
}

// 保留的测试入口：当前直接画雷达初始画面。
void radar_lcd_show_hello_world(void)
{
    if (!s_panel) {
        return;
    }

    radar_lcd_draw_frame(0);
}

// LCD 对外入口：接收某个角度的距离数据，保存红点并刷新一帧。
void radar_lcd_show_measurement(int angle, float distance_cm, bool valid)
{
    if (!s_panel) {
        return;
    }

    if (angle < 0) {
        angle = 0;
    } else if (angle > 180) {
        angle = 180;
    }

    int previous_angle = s_last_angle;
    int previous_direction = s_scan_direction;

    // 根据角度变化判断扫描方向，余辉和清屏都依赖这个方向。
    if (previous_angle >= 0 && angle != previous_angle) {
        s_scan_direction = (angle >= previous_angle) ? 1 : -1;
    }
    s_last_angle = angle;

    // 到端点或检测到换向时清空上一段扫描留下的红点。
    if ((previous_angle >= 0 && s_scan_direction != previous_direction) ||
        ((angle == 0 || angle == 180) && previous_angle != angle)) {
        radar_lcd_clear_targets();
    }

    // 有效距离画红点，无效/超范围则清掉该角度原来的点。
    if (valid && distance_cm >= RADAR_MIN_TARGET_DISTANCE_CM && distance_cm <= RADAR_MAX_DISTANCE_CM) {
        s_target_distance[angle] = distance_cm;
        s_target_valid[angle] = true;
    } else {
        s_target_valid[angle] = false;
    }

    radar_lcd_draw_frame(angle);
}
