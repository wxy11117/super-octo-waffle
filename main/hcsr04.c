#include "hcsr04.h"

#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

// HC-SR04/HC-SR05 接线：
// TRIG -> GPIO17
// ECHO -> GPIO16（注意 ECHO 是 5V 电平，建议用分压接入 ESP32）
#define HCSR04_TRIG_GPIO GPIO_NUM_17
#define HCSR04_ECHO_GPIO GPIO_NUM_16

// 当前雷达只显示 50cm 内目标，9ms 超时已经足够，能减少无回波时的阻塞时间。
#define HCSR04_TIMEOUT_US 9000

// 初始化超声波模块引脚：TRIG 输出，ECHO 输入。
void hcsr04_init(void)
{
    // TRIG 平时保持低电平，测距时输出 10us 高脉冲。
    gpio_config_t trig_config = {
        .pin_bit_mask = 1ULL << HCSR04_TRIG_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&trig_config));
    ESP_ERROR_CHECK(gpio_set_level(HCSR04_TRIG_GPIO, 0));

    // ECHO 由超声波模块输出，高电平持续时间代表回波飞行时间。
    gpio_config_t echo_config = {
        .pin_bit_mask = 1ULL << HCSR04_ECHO_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&echo_config));
}

// 读取一次距离，单位 cm。
// 返回 ESP_OK 表示读取成功，ESP_ERR_TIMEOUT 表示没有等到有效回波。
esp_err_t hcsr04_read_distance_cm(float *distance_cm)
{
    int64_t start_time = 0;
    int64_t end_time = 0;
    int64_t timeout_start = 0;

    // 发送触发脉冲：低 2us -> 高 10us -> 低。
    ESP_ERROR_CHECK(gpio_set_level(HCSR04_TRIG_GPIO, 0));
    esp_rom_delay_us(2);
    ESP_ERROR_CHECK(gpio_set_level(HCSR04_TRIG_GPIO, 1));
    esp_rom_delay_us(10);
    ESP_ERROR_CHECK(gpio_set_level(HCSR04_TRIG_GPIO, 0));

    // 等待 ECHO 从低变高，表示回波计时开始。
    timeout_start = esp_timer_get_time();
    while (gpio_get_level(HCSR04_ECHO_GPIO) == 0) {
        if (esp_timer_get_time() - timeout_start > HCSR04_TIMEOUT_US) {
            return ESP_ERR_TIMEOUT;
        }
    }
    start_time = esp_timer_get_time();

    // 等待 ECHO 从高变低，高电平宽度就是声波往返时间。
    timeout_start = start_time;
    while (gpio_get_level(HCSR04_ECHO_GPIO) == 1) {
        if (esp_timer_get_time() - timeout_start > HCSR04_TIMEOUT_US) {
            return ESP_ERR_TIMEOUT;
        }
    }
    end_time = esp_timer_get_time();

    int64_t pulse_width_us = end_time - start_time;

    // HC-SR04 常用换算：距离(cm) = 高电平时间(us) / 58。
    *distance_cm = pulse_width_us / 58.0f;

    return ESP_OK;
}
