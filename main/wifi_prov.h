#ifndef WIFI_PROV_H
#define WIFI_PROV_H

#include <stdbool.h>

// Brings up NVS, the default event loop, netif and Wi-Fi station mode.
// If no credentials are stored yet (or BOOT/GPIO0 is held during reset),
// starts BLE provisioning for the ESP BLE Prov app; otherwise connects with
// the stored credentials. Returns immediately: connection happens in the
// background and reconnects automatically. Starts mDNS once an IP is up.
void wifi_prov_start(void);

bool wifi_prov_is_connected(void);

#endif
