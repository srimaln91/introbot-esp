#include "esp_log.h"

#include "driver.h"
#include "hbridge_driver.h"
#include "mode_autonomous.h"
#include "mode_manager.h"

static const char *TAG = "MAIN";

void app_main(void)
{
    ESP_LOGI(TAG, "app started");

    vehicle_driver_t driver = hbridge_driver_create();
    mode_manager_init(driver);

    // Register every available mode
    mode_manager_register(DRIVE_MODE_AUTONOMOUS, mode_autonomous_create());
    // mode_manager_register(DRIVE_MODE_MANUAL_WIFI, mode_manual_wifi_create());

    mode_manager_switch_to(DRIVE_MODE_AUTONOMOUS);

    ESP_LOGI(TAG, "'%s' mode running; app_main returning", mode_manager_current_name());

    // The active mode's task continues to run via FreeRTOS.
    // It is safe to return from app_main
}