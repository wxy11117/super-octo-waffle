#pragma once

#include <stdbool.h>

void radar_lcd_init(void);
void radar_lcd_show_hello_world(void);
void radar_lcd_show_measurement(int angle, float distance_cm, bool valid);
