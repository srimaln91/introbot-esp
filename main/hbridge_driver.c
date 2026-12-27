#include "hbridge_driver.h"

#include "freertos/FreeRTOS.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "pins.h"

static const char *TAG = "HBRIDGE_DRIVER";

// Motor speed PWM: LEDC timer 1. Timer 0 / channel 0 belongs to the servo.
#define MOTOR_PWM_FREQ_HZ   20000
#define MOTOR_PWM_MAX_DUTY  1023
#define MOTOR_SPEED_PCT     50

// This driver only ever manages one physical robot, so a single static
// instance is fine. If a second physical vehicle ever needed driving,
// this would become heap-allocated per hbridge_driver_create() call.
typedef struct {
    uint8_t speed_pct;
} hbridge_ctx_t;

static hbridge_ctx_t s_ctx = {0};

static void shift_out(uint8_t value)
{
    gpio_set_level(SR_LATCH, 0);
    for (int i = 7; i >= 0; i--) {
        gpio_set_level(SR_CLOCK, 0);
        gpio_set_level(SR_DATA, (value >> i) & 0x01);
        gpio_set_level(SR_CLOCK, 1);
    }
    gpio_set_level(SR_LATCH, 1);
    gpio_set_level(SR_LATCH, 0);
}

static void enable_outputs(void)
{
    gpio_set_level(LEFT_EN, 1);
    gpio_set_level(RIGHT_EN, 1);
    gpio_set_level(SR_OE, 0);
}

static void motor_pwm_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_1,
        .freq_hz = MOTOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    const gpio_num_t pwm_pins[4] = { LR_PWM, LF_PWM, RF_PWM, RR_PWM };
    for (int i = 0; i < 4; i++) {
        ESP_ERROR_CHECK(ledc_bind_channel_timer(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1 + i, LEDC_TIMER_1));
        ledc_channel_config_t ch_cfg = {
            .gpio_num = pwm_pins[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = LEDC_CHANNEL_1 + i,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_1,
            .duty = 0,  // motors stay off until set_speed() is called
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    }
}

static void hbridge_forward(void *ctx)
{
    (void)ctx;
    uint8_t direction =
        (1 << 0) |  // Left AIN1
        (1 << 2) |  // Left BIN1
        (1 << 4) |  // Right AIN2
        (1 << 7);   // Right BIN2

    shift_out(direction);
    enable_outputs();
    ESP_LOGD(TAG, "direction configured to forward");
}

static void hbridge_backward(void *ctx)
{
    (void)ctx;
    uint8_t direction =
        (1 << 1) |  // Left AIN2
        (1 << 3) |  // Left BIN2
        (1 << 5) |  // Right AIN1
        (1 << 6);   // Right BIN1

    shift_out(direction);
    enable_outputs();
    ESP_LOGD(TAG, "direction configured to backward");
}

static void hbridge_turn_left(void *ctx)
{
    (void)ctx;
    uint8_t direction =
        (1 << 1) |  // Left AIN2
        (1 << 3) |  // Left BIN2
        (1 << 4) |  // Right AIN2
        (1 << 7);   // Right BIN2

    shift_out(direction);
    enable_outputs();
    ESP_LOGD(TAG, "direction configured to left");
}

static void hbridge_turn_right(void *ctx)
{
    (void)ctx;
    uint8_t direction =
        (1 << 0) |  // Left AIN1
        (1 << 2) |  // Left BIN1
        (1 << 5) |  // Right AIN1
        (1 << 6);   // Right BIN1

    shift_out(direction);
    enable_outputs();
    ESP_LOGD(TAG, "direction configured to right");
}

static void hbridge_stop(void *ctx)
{
    (void)ctx;
    gpio_set_level(LEFT_EN, 0);
    gpio_set_level(RIGHT_EN, 0);
    gpio_set_level(SR_OE, 1);
}

static void hbridge_set_speed(void *ctx, uint8_t percent)
{
    hbridge_ctx_t *self = (hbridge_ctx_t *)ctx;
    if (percent > 100) percent = 100;
    self->speed_pct = percent;
    uint32_t duty = (percent * MOTOR_PWM_MAX_DUTY) / 100;
    for (int i = 0; i < 4; i++) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1 + i, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1 + i);
    }
}

vehicle_driver_t hbridge_driver_create(void)
{
    gpio_config_t io_out_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask =
            // the four *_PWM pins are claimed by LEDC in motor_pwm_init()
            (1ULL << LEFT_EN) |
            (1ULL << RIGHT_EN) |
            (1ULL << SR_DATA) |
            (1ULL << SR_CLOCK) |
            (1ULL << SR_LATCH) |
            (1ULL << SR_OE),
    };
    ESP_ERROR_CHECK(gpio_config(&io_out_conf));

    motor_pwm_init();
    hbridge_set_speed(&s_ctx, MOTOR_SPEED_PCT);

    // Start disabled/stopped, matching the original power-up state.
    gpio_set_level(LEFT_EN, 0);
    gpio_set_level(RIGHT_EN, 0);
    gpio_set_level(SR_OE, 1);

    ESP_LOGI(TAG, "hbridge driver initialized");

    vehicle_driver_t driver = {
        .ctx                 = &s_ctx,
        .forward             = hbridge_forward,
        .backward            = hbridge_backward,
        .turn_left           = hbridge_turn_left,
        .turn_right          = hbridge_turn_right,
        .stop                = hbridge_stop,
        .set_speed           = hbridge_set_speed,
    };

    return driver;
}