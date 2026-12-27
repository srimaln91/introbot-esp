#ifndef VEHICLE_H
#define VEHICLE_H

#include <stdint.h>

// Driver interface. Every concrete driver (H-bridge, simulator, ...)
// fills one of these in and hands it to whichever drive_mode is active.
// Modes only ever call through this vtable — never touch hardware directly.
typedef struct {
    void *ctx;  // this driver instance's private data

    void (*forward)(void *ctx);
    void (*backward)(void *ctx);
    void (*turn_left)(void *ctx);
    void (*turn_right)(void *ctx);
    void (*stop)(void *ctx);
    void (*set_speed)(void *ctx, uint8_t percent);  // 0-100, applies to all motors
} vehicle_driver_t;

#endif