#ifndef MODE_MANUAL_H
#define MODE_MANUAL_H

#include <stdbool.h>
#include <stdint.h>

#include "drive_mode.h"

typedef enum {
    MANUAL_CMD_STOP = 0,
    MANUAL_CMD_FORWARD,
    MANUAL_CMD_BACKWARD,
    MANUAL_CMD_LEFT,
    MANUAL_CMD_RIGHT,
} manual_cmd_t;

// Builds a drive_mode_t for remote (web UI) driving. The mode itself has no
// task; commands are pushed in with mode_manual_command().
drive_mode_t mode_manual_create(void);

// Applies a drive command at the given speed (0-100). Safe to call from any
// task. Returns false (and does nothing) unless manual mode is active, so a
// stale browser tab can't fight the autonomous mode for the motors.
// Each call re-arms the dead-man timer: if no command follows within
// CONFIG_INTROBOT_MANUAL_DEADMAN_MS, the motors stop.
bool mode_manual_command(manual_cmd_t cmd, uint8_t speed);

#endif
