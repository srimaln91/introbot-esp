#ifndef OBSTACLE_SENSOR_H
#define OBSTACLE_SENSOR_H

// Servo-mounted HC-SR04 ultrasonic sensor. Separate from the motor driver
// so that modes which don't need it (manual) never touch it, and modes
// that do (autonomous) get it injected explicitly.

typedef struct {
    float left;
    float right;
} obstacle_distance;

// Configures the servo (LEDC timer 0 / channel 0) and the HC-SR04 GPIOs,
// then centres the servo. Call once at startup.
void obstacle_sensor_init(void);

// Returned when the echo pulse ended late: nothing within range (~4 m).
#define OBSTACLE_SENSOR_OUT_OF_RANGE  (-1.0f)
// Returned when the sensor never raised ECHO at all after a trigger. A
// working HC-SR04 always does, even with nothing in range, so this means
// it is unpowered, disconnected, or broken.
#define OBSTACLE_SENSOR_NO_RESPONSE   (-2.0f)
// Returned when the reading was implausible (below the sensor's 2 cm minimum
// range, or ECHO stuck high from an earlier ping) even after one retry.
// Not an obstacle and not a fault: just ignore it and read again.
#define OBSTACLE_SENSOR_INVALID       (-3.0f)

// Centres the servo if needed and returns the distance straight ahead in
// cm, or one of the negative codes above.
float obstacle_sensor_front_cm(void);

// Pans left then right and returns both distances. Out of range is
// reported as 999 cm (open space) and no response as 0 cm (assume blocked),
// so callers can simply pick the larger.
// Takes roughly 1.2 s because the servo has to move and settle.
obstacle_distance obstacle_sensor_scan_sides(void);

#endif
