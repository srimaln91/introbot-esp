#include "hbridge_driver.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "hal/gpio_types.h"
#include "iot_servo.h"
#include "rom/ets_sys.h"

static const char *TAG = "HBRIDGE_DRIVER";

#define LR_PWM  GPIO_NUM_22
#define LF_PWM  GPIO_NUM_21
#define RF_PWM  GPIO_NUM_18
#define RR_PWM  GPIO_NUM_19

#define LEFT_EN  GPIO_NUM_14
#define RIGHT_EN GPIO_NUM_13

// 74HC595 pins
#define SR_DATA  GPIO_NUM_33
#define SR_LATCH GPIO_NUM_26
#define SR_CLOCK GPIO_NUM_25
#define SR_OE    GPIO_NUM_27

// HC-SR04 ultrasonic module
#define USS_ECHO GPIO_NUM_23
#define USS_TRIG GPIO_NUM_4

#define SERVO_GPIO GPIO_NUM_32
#define SERVO_MIN_US 700
#define SERVO_MAX_US 2200

// Motor speed PWM: LEDC timer 1. Timer 0 / channel 0 belongs to the servo.
#define MOTOR_PWM_FREQ_HZ   20000
#define MOTOR_PWM_MAX_DUTY  1023
#define MOTOR_SPEED_PCT     50

// This driver only ever manages one physical robot, so a single static
// instance is fine. If a second physical vehicle ever needed driving,
// this would become heap-allocated per hbridge_driver_create() call.
typedef struct {
    servo_handle_t servo;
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

// static float read_ultrasonic_cm(void)
// {
//     gpio_set_level(USS_TRIG, 0);
//     ets_delay_us(2);

//     gpio_set_level(USS_TRIG, 1);
//     ets_delay_us(10);
//     gpio_set_level(USS_TRIG, 0);

//     int64_t start_wait = esp_timer_get_time();
//     while (gpio_get_level(USS_ECHO) == 0) {
//         if ((esp_timer_get_time() - start_wait) > 50000) {
//             ESP_LOGE(TAG, "Timeout waiting for Echo HIGH");
//             return -1.0f;
//         }
//     }

//     int64_t echo_start = esp_timer_get_time();
//     while (gpio_get_level(USS_ECHO) == 1) {
//         if ((esp_timer_get_time() - echo_start) > 50000) {
//             ESP_LOGE(TAG, "Timeout waiting for Echo LOW (out of range)");
//             return -1.0f;
//         }
//     }

//     int64_t echo_end = esp_timer_get_time();
//     int64_t duration = echo_end - echo_start;
//     return (duration * 0.0343f) / 2.0f;
// }

// static float get_left_distance(hbridge_ctx_t *self)
// {
//     iot_servo_write_angle(self->servo, 180);
//     vTaskDelay(pdMS_TO_TICKS(300));

//     float dist = read_ultrasonic_cm();
//     ESP_LOGI(TAG, "left distance: %.2f cm", dist);

//     iot_servo_write_angle(self->servo, 90);
//     vTaskDelay(pdMS_TO_TICKS(300));

//     return dist;
// }

// static float get_right_distance(hbridge_ctx_t *self)
// {
//     iot_servo_write_angle(self->servo, 0);
//     vTaskDelay(pdMS_TO_TICKS(300));

//     float dist = read_ultrasonic_cm();
//     ESP_LOGI(TAG, "right distance: %.2f cm", dist);

//     iot_servo_write_angle(self->servo, 90);
//     vTaskDelay(pdMS_TO_TICKS(300));

//     return dist;
// }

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
    ESP_LOGI(TAG, "direction configured to forward");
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
    ESP_LOGI(TAG, "direction configured to backward");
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
    ESP_LOGI(TAG, "direction configured to left");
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
    ESP_LOGI(TAG, "direction configured to right");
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
    (void)ctx;
    if (percent > 100) percent = 100;
    uint32_t duty = (percent * MOTOR_PWM_MAX_DUTY) / 100;
    for (int i = 0; i < 4; i++) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1 + i, duty);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1 + i);
    }
}

static float hbridge_get_front_distance(void *ctx)
{
    hbridge_ctx_t *self = (hbridge_ctx_t *)ctx;

    float current_angle = 90;
    iot_servo_read_angle(self->servo, &current_angle);
    if (current_angle != 90) {
        ESP_LOGI(TAG, "servo not centred, centering now");
        iot_servo_write_angle(self->servo, 90);
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    float dist = read_ultrasonic_cm();
    ESP_LOGI(TAG, "front distance: %.2f cm", dist);
    return dist;
}

// static obstacle_distance hbridge_scan_sides(void *ctx)
// {
//     hbridge_ctx_t *self = (hbridge_ctx_t *)ctx;
//     obstacle_distance dist;

//     dist.left = get_left_distance(self);
//     dist.right = get_right_distance(self);

//     // A timeout (-1.0) means "no echo" = open space, not a wall at 0 cm.
//     // Map invalid readings to a large distance so the turn decision
//     // favours the genuinely open side.
//     if (dist.left <= 0)  dist.left = 999.0f;
//     if (dist.right <= 0) dist.right = 999.0f;

//     return dist;
// }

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
            (1ULL << SR_OE) |
            (1ULL << USS_TRIG),
    };
    gpio_config(&io_out_conf);

    gpio_config_t io_in_conf = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << USS_ECHO),
    };
    gpio_config(&io_in_conf);

    motor_pwm_init();
    hbridge_set_speed(&s_ctx, MOTOR_SPEED_PCT);

    // Start disabled/stopped, matching the original power-up state.
    gpio_set_level(LEFT_EN, 0);
    gpio_set_level(RIGHT_EN, 0);
    gpio_set_level(SR_OE, 1);

    servo_config_t servo_cfg = {
        .max_angle = 180,
        .min_width_us = SERVO_MIN_US,
        .max_width_us = SERVO_MAX_US,
        .freq = 50,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_number = LEDC_TIMER_0,
        .channel = LEDC_CHANNEL_0,
        .gpio_num = SERVO_GPIO,
    };
    ESP_ERROR_CHECK(iot_servo_new(&servo_cfg, &s_ctx.servo));

    // Centre first and let it settle before anything asks for a scan.
    ESP_ERROR_CHECK(iot_servo_write_angle(s_ctx.servo, 90));
    ESP_LOGI(TAG, "servo centred on GPIO%d (%d-%dus)", SERVO_GPIO, SERVO_MIN_US, SERVO_MAX_US);
    vTaskDelay(pdMS_TO_TICKS(1000));

    ESP_LOGI(TAG, "hbridge driver initialized");

    vehicle_driver_t driver = {
        .ctx                 = &s_ctx,
        .forward             = hbridge_forward,
        .backward            = hbridge_backward,
        .turn_left           = hbridge_turn_left,
        .turn_right          = hbridge_turn_right,
        .stop                = hbridge_stop,
        .set_speed           = hbridge_set_speed
    };

    return driver;
}