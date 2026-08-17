#pragma once

#include "esp_err.h"

// 初始化 HC-SR04/HC-SR05 的 TRIG/ECHO 引脚。
void hcsr04_init(void);

// 读取一次距离，单位 cm；成功返回 ESP_OK，超时返回 ESP_ERR_TIMEOUT。
esp_err_t hcsr04_read_distance_cm(float *distance_cm);
