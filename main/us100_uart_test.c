#include <stdint.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define US100_UART UART_NUM_1
#define US100_TX_GPIO GPIO_NUM_17
#define US100_RX_GPIO GPIO_NUM_16

static const char *TAG = "US-100-UART";

void app_main(void)
{
    const uart_config_t config = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_ERROR_CHECK(uart_driver_install(US100_UART, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(US100_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(US100_UART, US100_TX_GPIO, US100_RX_GPIO,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    ESP_LOGI(TAG, "UART-mode test started: TX=GPIO17, RX=GPIO16, 9600 8N1");

    while (1) {
        const uint8_t command = 0x55;
        uint8_t response[2] = {0};

        uart_flush_input(US100_UART);
        uart_write_bytes(US100_UART, &command, 1);
        uart_wait_tx_done(US100_UART, pdMS_TO_TICKS(100));

        int received = uart_read_bytes(US100_UART, response, sizeof(response),
                                       pdMS_TO_TICKS(300));
        if (received == 2) {
            uint16_t distance_mm = ((uint16_t)response[0] << 8) | response[1];
            ESP_LOGI(TAG, "Distance: %.1f cm (raw %u mm)", distance_mm / 10.0f,
                     (unsigned)distance_mm);
        } else {
            ESP_LOGW(TAG, "No UART response (received %d/2 bytes)", received);
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
