#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_lcd_sh8601.h"

#ifdef __cplusplus
extern "C" {
#endif

extern const sh8601_lcd_init_cmd_t g_sh8601_init_cmds[];
extern const size_t g_sh8601_init_cmd_count;

#ifdef __cplusplus
}
#endif
