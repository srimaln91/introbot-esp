#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

// Latest robot state for display. Producers (sensor, modes) write to it from
// their own tasks; consumers (web server) take a consistent snapshot. Nothing
// here controls the robot — it is read-only reporting.

#define TELEMETRY_ACTION_LEN 32

typedef struct {
    float servo_angle;      // last commanded angle: 0 = right, 90 = ahead, 180 = left
    float distance_cm;      // last reading, or an OBSTACLE_SENSOR_* code (< 0)
    float distance_angle;   // servo angle that reading was taken at
    int64_t distance_us;    // esp_timer time of that reading, 0 = never
    float scan_left_cm;     // last side scan (after the sensor's 999 / 0 mapping)
    float scan_right_cm;
    int64_t scan_us;        // 0 = never scanned
    char action[TELEMETRY_ACTION_LEN];  // e.g. "forward", "scanning"
} telemetry_t;

void telemetry_set_servo(float angle);
void telemetry_set_distance(float angle, float cm);
void telemetry_set_scan(float left_cm, float right_cm);
void telemetry_set_action(const char *action);

void telemetry_get(telemetry_t *out);

#endif
