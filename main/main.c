#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>

#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hcsr04.h"
#include "radar_lcd.h"

// 舵机 PWM 信号脚：SG90 的橙色/黄色信号线接这里。
#define SERVO_GPIO GPIO_NUM_18

// 无源蜂鸣器 PWM 信号脚：蜂鸣器 + 接 GPIO21，- 接 GND。
#define BUZZER_GPIO GPIO_NUM_21

// 舵机使用 LEDC 定时器0/通道0，和蜂鸣器分开，避免互相影响。
#define SERVO_LEDC_MODE LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_TIMER LEDC_TIMER_0
#define SERVO_LEDC_CHANNEL LEDC_CHANNEL_0
#define SERVO_LEDC_DUTY_RES LEDC_TIMER_14_BIT

// 无源蜂鸣器使用 LEDC 定时器1/通道1，通过改变频率发出不同音调。
#define BUZZER_LEDC_MODE LEDC_LOW_SPEED_MODE
#define BUZZER_LEDC_TIMER LEDC_TIMER_1
#define BUZZER_LEDC_CHANNEL LEDC_CHANNEL_1
#define BUZZER_LEDC_DUTY_RES LEDC_TIMER_10_BIT

// SG90 常用 50Hz PWM，脉宽约 500us~2500us 对应 0°~180°。
#define SERVO_FREQ_HZ 50
#define SERVO_PERIOD_US 20000
#define SERVO_MIN_PULSE_US 500
#define SERVO_MAX_PULSE_US 2500

// 蜂鸣器声音参数：背景音为双音 ping，30cm 内切换为高频报警音。
#define BUZZER_INIT_FREQ_HZ 1000
#define BUZZER_DUTY_DIVIDER 4
#define BUZZER_SCAN_LOW_FREQ_HZ 880
#define BUZZER_SCAN_HIGH_FREQ_HZ 1320
#define BUZZER_ALERT_FREQ_HZ 2400
#define BUZZER_ALERT_DISTANCE_CM 30.0f
#define BUZZER_ALERT_HOLD_MS 600

// 扫描与刷新参数：舵机每 30ms 走 1°，LCD 任务尽量更快刷新画面。
#define SERVO_STEP_DEGREE 1
#define SERVO_STEP_DELAY_MS 30
#define LCD_REFRESH_DELAY_MS 14

// 测距参数：每 2° 采样一次，每个采样点读 3 次并取中值，减少跳点。
#define DISTANCE_SAMPLE_STEP_DEGREE 2
#define DISTANCE_MEDIAN_SAMPLE_COUNT 3
#define DISTANCE_MEDIAN_SAMPLE_GAP_MS 5

// 置 1 时只显示 LCD 测试画面，正常雷达运行保持 0。
#define LCD_HELLO_WORLD_TEST 0

static const char *TAG = "RADAR";

// 多任务共享的当前舵机角度，servo_scan_task 写，radar_display_task 读。
static volatile int s_servo_angle = 0;

// 蜂鸣器报警保持到这个时间点；检测到 30cm 内障碍物时会刷新它。
static volatile uint32_t s_buzzer_alert_until_ms = 0;

// 返回系统运行毫秒数，用于蜂鸣器报警保持时间判断。
static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

// 把角度换算成 LEDC 占空比，最终输出对应的舵机 PWM 脉宽。
static uint32_t servo_angle_to_duty(int angle)
{
    const uint32_t max_duty = (1UL << SERVO_LEDC_DUTY_RES) - 1;
    uint32_t pulse_us = SERVO_MIN_PULSE_US +
                        ((SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) * angle) / 180;

    return (pulse_us * max_duty) / SERVO_PERIOD_US;
}

// 设置舵机角度。真正的动作由 LEDC PWM 持续输出完成。
static void servo_set_angle(int angle)
{
    uint32_t duty = servo_angle_to_duty(angle);

    ESP_ERROR_CHECK(ledc_set_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(SERVO_LEDC_MODE, SERVO_LEDC_CHANNEL));
}

// 初始化舵机 PWM 通道，并先转到 0°。
static void servo_init(void)
{
    ledc_timer_config_t timer_config = {
        .speed_mode = SERVO_LEDC_MODE,
        .duty_resolution = SERVO_LEDC_DUTY_RES,
        .timer_num = SERVO_LEDC_TIMER,
        .freq_hz = SERVO_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    ledc_channel_config_t channel_config = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = SERVO_LEDC_MODE,
        .channel = SERVO_LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = SERVO_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel_config));

    servo_set_angle(0);
}

// 给无源蜂鸣器输出指定频率的方波。占空比调低一点，声音没那么刺耳。
static void buzzer_set_tone(uint32_t freq_hz)
{
    const uint32_t max_duty = (1UL << BUZZER_LEDC_DUTY_RES) - 1;
    const uint32_t duty = max_duty / BUZZER_DUTY_DIVIDER;

    ESP_ERROR_CHECK(ledc_set_freq(BUZZER_LEDC_MODE, BUZZER_LEDC_TIMER, freq_hz));
    ESP_ERROR_CHECK(ledc_set_duty(BUZZER_LEDC_MODE, BUZZER_LEDC_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(BUZZER_LEDC_MODE, BUZZER_LEDC_CHANNEL));
}

// 关闭蜂鸣器输出。
static void buzzer_off(void)
{
    ESP_ERROR_CHECK(ledc_set_duty(BUZZER_LEDC_MODE, BUZZER_LEDC_CHANNEL, 0));
    ESP_ERROR_CHECK(ledc_update_duty(BUZZER_LEDC_MODE, BUZZER_LEDC_CHANNEL));
}

// 发一个简单的蜂鸣声：响 on_ms，停 off_ms。
static void buzzer_beep(uint32_t freq_hz, int on_ms, int off_ms)
{
    buzzer_set_tone(freq_hz);
    vTaskDelay(pdMS_TO_TICKS(on_ms));
    buzzer_off();
    vTaskDelay(pdMS_TO_TICKS(off_ms));
}

// 判断当前是否处在 30cm 内障碍物报警保持期。
static bool buzzer_alert_active(void)
{
    return (int32_t)(s_buzzer_alert_until_ms - now_ms()) > 0;
}

// 初始化蜂鸣器 PWM 通道。无源蜂鸣器必须用 PWM 才能发出音调。
static void buzzer_init(void)
{
    ledc_timer_config_t timer_config = {
        .speed_mode = BUZZER_LEDC_MODE,
        .duty_resolution = BUZZER_LEDC_DUTY_RES,
        .timer_num = BUZZER_LEDC_TIMER,
        .freq_hz = BUZZER_INIT_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    ledc_channel_config_t channel_config = {
        .gpio_num = BUZZER_GPIO,
        .speed_mode = BUZZER_LEDC_MODE,
        .channel = BUZZER_LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = BUZZER_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel_config));

    buzzer_off();
}

// 在指定角度更新雷达数据：按需测距、做中值滤波、更新 LCD 和蜂鸣器报警状态。
static void update_radar_at_angle(int angle, bool sample_distance)
{
    float distance_cm = 0.0f;
    esp_err_t ret = ESP_ERR_INVALID_STATE;

    if (sample_distance) {
        float samples[DISTANCE_MEDIAN_SAMPLE_COUNT] = {0.0f};
        int sample_count = 0;

        // 连续读取 3 次，失败的读数丢弃；后面用有效读数的中值。
        for (int i = 0; i < DISTANCE_MEDIAN_SAMPLE_COUNT; i++) {
            float sample_cm = 0.0f;
            if (hcsr04_read_distance_cm(&sample_cm) == ESP_OK) {
                samples[sample_count++] = sample_cm;
            }

            if (i + 1 < DISTANCE_MEDIAN_SAMPLE_COUNT) {
                vTaskDelay(pdMS_TO_TICKS(DISTANCE_MEDIAN_SAMPLE_GAP_MS));
            }
        }

        if (sample_count > 0) {
            // 样本数量很少，直接用简单排序即可，避免引入复杂算法。
            for (int i = 0; i < sample_count - 1; i++) {
                for (int j = i + 1; j < sample_count; j++) {
                    if (samples[j] < samples[i]) {
                        float temp = samples[i];
                        samples[i] = samples[j];
                        samples[j] = temp;
                    }
                }
            }

            distance_cm = samples[sample_count / 2];
            ret = ESP_OK;
        } else {
            ret = ESP_ERR_TIMEOUT;
        }
    }

    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "Angle: %d deg, Distance: %.2f cm", angle, distance_cm);
        if (distance_cm <= BUZZER_ALERT_DISTANCE_CM) {
            s_buzzer_alert_until_ms = now_ms() + BUZZER_ALERT_HOLD_MS;
        }
        radar_lcd_show_measurement(angle, distance_cm, true);
    } else {
        if (sample_distance) {
            ESP_LOGW(TAG, "Angle: %d deg, measure timeout", angle);
        }
        radar_lcd_show_measurement(angle, 0.0f, false);
    }
}

// 蜂鸣器任务：正常扫描时播放柔和双音 ping，报警时播放急促高频音。
static void buzzer_task(void *arg)
{
    (void)arg;

    while (1) {
        if (buzzer_alert_active()) {
            buzzer_beep(BUZZER_ALERT_FREQ_HZ, 80, 70);
        } else {
            buzzer_set_tone(BUZZER_SCAN_LOW_FREQ_HZ);
            vTaskDelay(pdMS_TO_TICKS(10));
            buzzer_off();
            vTaskDelay(pdMS_TO_TICKS(25));

            buzzer_set_tone(BUZZER_SCAN_HIGH_FREQ_HZ);
            vTaskDelay(pdMS_TO_TICKS(16));
            buzzer_off();
            vTaskDelay(pdMS_TO_TICKS(260));
        }
    }
}

// 舵机扫描任务：独立固定节拍运行，避免被 LCD 刷新和超声波测距卡住。
static void servo_scan_task(void *arg)
{
    (void)arg;

    int angle = 0;
    int direction = 1;
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        servo_set_angle(angle);
        s_servo_angle = angle;

        // 到 0° 或 180° 后反向，形成雨刮器一样的来回扫描。
        angle += direction * SERVO_STEP_DEGREE;
        if (angle >= 180) {
            angle = 180;
            direction = -1;
        } else if (angle <= 0) {
            angle = 0;
            direction = 1;
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SERVO_STEP_DELAY_MS));
    }
}

// 雷达显示任务：读取当前舵机角度，按角度间隔采样超声波，并刷新 LCD。
static void radar_display_task(void *arg)
{
    (void)arg;

    int last_display_angle = -1;
    int last_sample_angle = -DISTANCE_SAMPLE_STEP_DEGREE;

    while (1) {
        int angle = s_servo_angle;
        bool sample_distance = false;

        if (angle != last_display_angle) {
            // 每隔 DISTANCE_SAMPLE_STEP_DEGREE 度测一次距离，端点强制采样。
            if (abs(angle - last_sample_angle) >= DISTANCE_SAMPLE_STEP_DEGREE ||
                angle == 0 || angle == 180) {
                sample_distance = true;
                last_sample_angle = angle;
            }

            update_radar_at_angle(angle, sample_distance);
            last_display_angle = angle;
        }

        vTaskDelay(pdMS_TO_TICKS(LCD_REFRESH_DELAY_MS));
    }
}

void app_main(void)
{
#if LCD_HELLO_WORLD_TEST
    // LCD 单独测试模式，不启动舵机/超声波/蜂鸣器。
    radar_lcd_init();
    radar_lcd_show_hello_world();

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#else
    // 正常雷达模式：初始化硬件，然后启动三个并行任务。
    servo_init();
    buzzer_init();
    hcsr04_init();
    radar_lcd_init();

    xTaskCreate(servo_scan_task, "servo_scan", 2048, NULL, 6, NULL);
    xTaskCreate(radar_display_task, "radar_display", 4096, NULL, 4, NULL);
    xTaskCreate(buzzer_task, "buzzer", 2048, NULL, 3, NULL);
#endif

}
