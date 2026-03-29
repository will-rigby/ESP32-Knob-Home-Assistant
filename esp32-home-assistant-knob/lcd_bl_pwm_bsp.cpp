#include "lcd_bl_pwm_bsp.h"
#include "esp_err.h"
#include "driver/ledc.h"
#include "lcd_config.h"

// Configures the LEDC timer/channel used to drive the LCD backlight pin.
void lcd_bl_pwm_bsp_init(uint16_t duty)
{
    ledc_timer_config_t timer_conf = {};
    timer_conf.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_conf.duty_resolution = LEDC_TIMER_8_BIT;
    timer_conf.timer_num = LEDC_TIMER_3;
    timer_conf.freq_hz = 50 * 1000;
    timer_conf.clk_cfg = LEDC_AUTO_CLK;

    ledc_channel_config_t ledc_conf = {};
    ledc_conf.gpio_num = EXAMPLE_PIN_NUM_BK_LIGHT;
    ledc_conf.speed_mode = LEDC_LOW_SPEED_MODE;
    ledc_conf.channel = LEDC_CHANNEL_1;
    ledc_conf.intr_type = LEDC_INTR_DISABLE;
    ledc_conf.timer_sel = LEDC_TIMER_3;
    ledc_conf.duty = duty;
    ledc_conf.hpoint = 0;
    ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_timer_config(&timer_conf));
    ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_channel_config(&ledc_conf));
}

// Updates the backlight PWM duty cycle after initialization.
void setUpdutySubdivide(uint16_t duty)
{
    ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty));
    ESP_ERROR_CHECK_WITHOUT_ABORT(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1));
}
