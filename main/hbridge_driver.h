#ifndef HBRIDGE_DRIVER_H
#define HBRIDGE_DRIVER_H

#include "driver.h"

// Initializes all GPIO/LEDC/servo hardware and returns a fully-populated
// vehicle_driver_t backed by it. Call once at startup, before starting
// any drive mode.
vehicle_driver_t hbridge_driver_create(void);

#endif