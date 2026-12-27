#include "obstacle_sensor.h"

#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "iot_servo.h"
#include "pins.h"
#include "telemetry.h"

static const char *TAG = "OBSTACLE_SENSOR";

#define SERVO_MIN_US     700
#define SERVO_MAX_US     2200
#define SERVO_CENTRE     90
#define SERVO_SETTLE_MS  300
#define ECHO_TIMEOUT_US  50000
// HC-SR04 datasheet: allow >= 60 ms per measurement cycle, otherwise the
// next ping can pick up echoes of the previous one.
#define MIN_PING_INTERVAL_US 60000
#define MIN_VALID_CM         2.0f

static servo_handle_t s_servo;
static int64_t s_last_ping_us;

static float ping_once(void)
{
    // Respect the minimum measurement cycle.
    while (esp_timer_get_time() - s_last_ping_us < MIN_PING_INTERVAL_US) {
        vTaskDelay(1);
    }

    // If ECHO is still high from an earlier ping, the "wait for HIGH" step
    // below would pass instantly and time only the tail of the old pulse,
    // giving bogus readings of a few millimetres.
    int64_t settle = esp_timer_get_time();
    while (gpio_get_level(USS_ECHO) == 1) {
        if (esp_timer_get_time() - settle > ECHO_TIMEOUT_US) {
            s_last_ping_us = esp_timer_get_time();
            return OBSTACLE_SENSOR_INVALID;
        }
    }

    s_last_ping_us = esp_timer_get_time();
    gpio_set_level(USS_TRIG, 0);
    esp_rom_delay_us(2);
    gpio_set_level(USS_TRIG, 1);
    esp_rom_delay_us(10);
    gpio_set_level(USS_TRIG, 0);

    int64_t start_wait = esp_timer_get_time();
    while (gpio_get_level(USS_ECHO) == 0) {
        if ((esp_timer_get_time() - start_wait) > ECHO_TIMEOUT_US) {
            return OBSTACLE_SENSOR_NO_RESPONSE;  // caller logs the fault
        }
    }

    int64_t echo_start = esp_timer_get_time();
    while (gpio_get_level(USS_ECHO) == 1) {
        if ((esp_timer_get_time() - echo_start) > ECHO_TIMEOUT_US) {
            return OBSTACLE_SENSOR_OUT_OF_RANGE;
        }
    }

    int64_t duration = esp_timer_get_time() - echo_start;
    float cm = (duration * 0.0343f) / 2.0f;
    return (cm < MIN_VALID_CM) ? OBSTACLE_SENSOR_INVALID : cm;
}

static float read_ultrasonic_cm(void)
{
    float cm = ping_once();
    if (cm == OBSTACLE_SENSOR_INVALID) {
        cm = ping_once();  // one retry; the next cycle is already 60 ms away
    }
    return cm;
}

// Every servo move and reading goes through these two, so the telemetry
// always matches what the hardware is doing.
static void servo_move(float angle)
{
    iot_servo_write_angle(s_servo, angle);
    telemetry_set_servo(angle);
    vTaskDelay(pdMS_TO_TICKS(SERVO_SETTLE_MS));
}

static float measure(float angle)
{
    float cm = read_ultrasonic_cm();
    if (cm != OBSTACLE_SENSOR_INVALID) {
        telemetry_set_distance(angle, cm);
    }
    return cm;
}

static float distance_at_angle(float angle)
{
    servo_move(angle);
    return measure(angle);
}

void obstacle_sensor_init(void)
{
    gpio_config_t trig_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << USS_TRIG,
    };
    ESP_ERROR_CHECK(gpio_config(&trig_conf));

    gpio_config_t echo_conf = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = 1ULL << USS_ECHO,
    };
    ESP_ERROR_CHECK(gpio_config(&echo_conf));

    servo_config_t servo_cfg = {
        .max_angle = 180,
        .min_width_us = SERVO_MIN_US,
        .max_width_us = SERVO_MAX_US,
        .freq = 50,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_number = LEDC_TIMER_0,   // motors use timer 1, channels 1-4
        .channel = LEDC_CHANNEL_0,
        .gpio_num = SERVO_GPIO,
    };
    ESP_ERROR_CHECK(iot_servo_new(&servo_cfg, &s_servo));

    // Centre first and let it settle before anything asks for a scan.
    ESP_ERROR_CHECK(iot_servo_write_angle(s_servo, SERVO_CENTRE));
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGI(TAG, "servo centred on GPIO%d (%d-%dus)", SERVO_GPIO, SERVO_MIN_US, SERVO_MAX_US);
}

float obstacle_sensor_front_cm(void)
{
    float current_angle = SERVO_CENTRE;
    iot_servo_read_angle(s_servo, &current_angle);
    // read_angle() converts back from the LEDC duty, so it is never exactly
    // 90.0; an exact compare made every reading re-centre and wait 300 ms.
    if (fabsf(current_angle - SERVO_CENTRE) > 2.0f) {
        servo_move(SERVO_CENTRE);
    }
    return measure(SERVO_CENTRE);
}

obstacle_distance obstacle_sensor_scan_sides(void)
{
    obstacle_distance dist = {
        .left  = distance_at_angle(180),
        .right = distance_at_angle(0),
    };
    servo_move(SERVO_CENTRE);

    ESP_LOGI(TAG, "scan: left %.1f cm, right %.1f cm", dist.left, dist.right);

    if (dist.left == OBSTACLE_SENSOR_OUT_OF_RANGE)  dist.left = 999.0f;
    if (dist.right == OBSTACLE_SENSOR_OUT_OF_RANGE) dist.right = 999.0f;
    if (dist.left < 0)  dist.left = 0.0f;    // no response / invalid: assume blocked
    if (dist.right < 0) dist.right = 0.0f;
    telemetry_set_scan(dist.left, dist.right);
    return dist;
}
