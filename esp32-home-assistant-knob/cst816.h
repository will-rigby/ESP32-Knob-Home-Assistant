#pragma once

#include <stdint.h>

void touch_init();
bool touch_get(uint16_t *x, uint16_t *y);
