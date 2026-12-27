#ifndef MODE_AUTONOMOUS_H
#define MODE_AUTONOMOUS_H

#include "drive_mode.h"

// Anything closer than this straight ahead triggers reverse-scan-turn.
#define AUTONOMOUS_OBSTACLE_CM 50

// Builds a drive_mode_t for the obstacle-avoidance autonomous mode.
// Requires obstacle_sensor_init() to have been called first.
// Calling this does not start anything yet — call mode.start(mode.ctx, driver)
// to actually begin running.
drive_mode_t mode_autonomous_create(void);

#endif