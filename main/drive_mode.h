#ifndef DRIVE_MODE_H
#define DRIVE_MODE_H

#include "driver.h"  // vehicle_driver_t, obstacle_distance

// Every driving mode (autonomous, manual/wifi, AI, remote-internet, ...)
// implements this interface. A mode owns no hardware state directly —
// it only ever talks to the vehicle through the injected vehicle_driver_t.
typedef struct {
    void *ctx;          // this mode's own instance data
    const char *name;   // for logging / web UI display

    // Begin running this mode. Must return promptly — if the mode needs
    // a loop (autonomous) or a server (manual), start it as its own task
    // and return. driver must stay valid until stop() returns.
    void (*start)(void *ctx, const vehicle_driver_t *driver);

    // Stop this mode. Must block until the mode has fully torn down
    // (task deleted, server stopped, motors stopped) so the caller can
    // safely hand the driver to a different mode immediately after.
    void (*stop)(void *ctx);
} drive_mode_t;

#endif