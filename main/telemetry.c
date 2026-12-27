#include "telemetry.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "esp_timer.h"

static telemetry_t s_tm = {
    .servo_angle = 90,
    .distance_angle = 90,
    .action = "idle",
};
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

void telemetry_set_servo(float angle)
{
    taskENTER_CRITICAL(&s_lock);
    s_tm.servo_angle = angle;
    taskEXIT_CRITICAL(&s_lock);
}

void telemetry_set_distance(float angle, float cm)
{
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_lock);
    s_tm.distance_cm = cm;
    s_tm.distance_angle = angle;
    s_tm.distance_us = now;
    taskEXIT_CRITICAL(&s_lock);
}

void telemetry_set_scan(float left_cm, float right_cm)
{
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_lock);
    s_tm.scan_left_cm = left_cm;
    s_tm.scan_right_cm = right_cm;
    s_tm.scan_us = now;
    taskEXIT_CRITICAL(&s_lock);
}

void telemetry_set_action(const char *action)
{
    taskENTER_CRITICAL(&s_lock);
    strlcpy(s_tm.action, action, sizeof(s_tm.action));
    taskEXIT_CRITICAL(&s_lock);
}

void telemetry_get(telemetry_t *out)
{
    taskENTER_CRITICAL(&s_lock);
    *out = s_tm;
    taskEXIT_CRITICAL(&s_lock);
}
