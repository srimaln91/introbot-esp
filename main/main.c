#include "esp_log.h"

#include "driver.h"
#include "hbridge_driver.h"
#include "mode_autonomous.h"
#include "mode_manager.h"
#include "mode_manual.h"
#include "obstacle_sensor.h"
#include "web_server.h"
#include "wifi_prov.h"

static const char *TAG = "MAIN";

// Mode entered at power-up. Manual is the safe default: the robot sits
// still until someone drives it or picks Autonomous in the web UI.
#define BOOT_MODE DRIVE_MODE_MANUAL_WIFI

void app_main(void)
{
    ESP_LOGI(TAG, "app started");

    obstacle_sensor_init();
    vehicle_driver_t driver = hbridge_driver_create();
    mode_manager_init(driver);

    // Register every available mode
    mode_manager_register(DRIVE_MODE_AUTONOMOUS, mode_autonomous_create());
    mode_manager_register(DRIVE_MODE_MANUAL_WIFI, mode_manual_create());

    mode_manager_switch_to(BOOT_MODE);

    wifi_prov_start();
    web_server_start();

    ESP_LOGI(TAG, "'%s' mode running; app_main returning", mode_manager_current_name());

    // Modes, Wi-Fi and the web server all run in their own FreeRTOS tasks.
    // It is safe to return from app_main.
}
