#ifndef MODE_AUTONOMOUS_H
#define MODE_AUTONOMOUS_H

#include "drive_mode.h"

typedef struct {
    float left;
    float right;
} obstacle_distance;

// Builds a drive_mode_t for the obstacle-avoidance autonomous mode.
// Calling this does not start anything yet — call mode.start(mode.ctx, driver)
// to actually begin running.
drive_mode_t mode_autonomous_create(void);

#endif