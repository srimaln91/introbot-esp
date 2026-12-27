#ifndef MODE_MANAGER_H
#define MODE_MANAGER_H

#include <stdbool.h>

#include "driver.h"
#include "drive_mode.h"

typedef enum {
    DRIVE_MODE_AUTONOMOUS = 0,
    DRIVE_MODE_MANUAL_WIFI,
    DRIVE_MODE_COUNT,  // used to size arrays, keep this last
} drive_mode_id_t;


void mode_manager_init(vehicle_driver_t driver);
void mode_manager_register(drive_mode_id_t id, drive_mode_t mode);
bool mode_manager_switch_to(drive_mode_id_t id);
const char *mode_manager_current_name(void);

// Looks up a registered mode by its drive_mode_t.name. Returns false if
// no registered mode has that name.
bool mode_manager_find(const char *name, drive_mode_id_t *out_id);

#endif
