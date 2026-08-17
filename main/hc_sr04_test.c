#include <stdio.h>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define HCSR04_TRIG_GPIO GPIO_NUM_17
#define HCSR04_ECHO_GPIO GPIO_NUM_16

#define HCSR04_TIMEOUT_US 30000

static const char *TAG = "HC-SR04";

typedef enum {
    HCSR04_MEASURE_OK = 0,
    HCSR04_TIMEOUT_WAIT_RISE,
    HCSR04_TIMEOUT_WAIT_FALL,
} hcsr04_measure_result_t;

static void hcsr04_init(void)
{
    gpio_config_t trig_config = {
        .pin_bit_mask = 1ULL << HCSR04_TRIG_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&trig_config));
    ESP_ERROR_CHECK(gpio_set_level(HCSR04_TRIG_GPIO, 0));

    gpio_config_t echo_config = {
        .pin_bit_mask = 1ULL << HCSR04_ECHO_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&echo_config));
}

static hcsr04_measure_result_t hcsr04_read_distance_cm(float *distance_cm)
{
    int64_t start_time = 0;
    int64_t end_time = 0;
    int64_t timeout_start = 0;

    ESP_ERROR_CHECK(gpio_set_level(HCSR04_TRIG_GPIO, 0));
    esp_rom_delay_us(2);
    ESP_ERROR_CHECK(gpio_set_level(HCSR04_TRIG_GPIO, 1));
    esp_rom_delay_us(10);
    ESP_ERROR_CHECK(gpio_set_level(HCSR04_TRIG_GPIO, 0));

    timeout_start = esp_timer_get_time();
    while (gpio_get_level(HCSR04_ECHO_GPIO) == 0) {
        if (esp_timer_get_time() - timeout_start > HCSR04_TIMEOUT_US) {
            return HCSR04_TIMEOUT_WAIT_RISE;
        }
    }
    start_time = esp_timer_get_time();

    timeout_start = start_time;
    while (gpio_get_level(HCSR04_ECHO_GPIO) == 1) {
        if (esp_timer_get_time() - timeout_start > HCSR04_TIMEOUT_US) {
            return HCSR04_TIMEOUT_WAIT_FALL;
        }
    }
    end_time = esp_timer_get_time();

    int64_t pulse_width_us = end_time - start_time;
    *distance_cm = pulse_width_us / 58.0f;

    return HCSR04_MEASURE_OK;
}

void app_main(void)
{
    hcsr04_init();
    ESP_LOGI(TAG, "Diagnostic firmware started: TRIG=GPIO%d, ECHO=GPIO%d, idle ECHO=%d",
             HCSR04_TRIG_GPIO, HCSR04_ECHO_GPIO, gpio_get_level(HCSR04_ECHO_GPIO));

    while (1) {
        float distance_cm = 0.0f;
        hcsr04_measure_result_t ret = hcsr04_read_distance_cm(&distance_cm);

        if (ret == HCSR04_MEASURE_OK) {
            ESP_LOGI(TAG, "Distance: %.2f cm", distance_cm);
        } else if (ret == HCSR04_TIMEOUT_WAIT_RISE) {
            ESP_LOGW(TAG, "No rising edge: ECHO stayed LOW (check VCC/GND, TRIG GPIO17 and ECHO GPIO16)");
        } else {
            ESP_LOGW(TAG, "No falling edge: ECHO stayed HIGH (check ECHO wiring/voltage)");
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
