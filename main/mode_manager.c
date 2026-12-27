#include "mode_manager.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"

static const char *TAG = "MODE_MGR";

typedef struct {
    vehicle_driver_t driver;
    drive_mode_t modes[DRIVE_MODE_COUNT];
    bool registered[DRIVE_MODE_COUNT];
    drive_mode_id_t active_id;
    bool has_active;
    SemaphoreHandle_t lock;
} mode_manager_t;

// Static storage: this is what makes `driver` safe to hand to
// long-lived mode tasks regardless of what calls mode_manager_init()
// or how long that caller's own stack frame survives.
static mode_manager_t s_mgr = {0};

static bool driver_vtable_complete(const vehicle_driver_t *d)
{
    return d->forward && d->backward && d->turn_left && d->turn_right &&
           d->stop && d->set_speed;
}

void mode_manager_init(vehicle_driver_t driver)
{
    if (!driver_vtable_complete(&driver)) {
        ESP_LOGE(TAG, "driver vtable incomplete — aborting");
        abort();
    }

    s_mgr.driver = driver;  // struct copy into static storage
    memset(s_mgr.registered, 0, sizeof(s_mgr.registered));
    s_mgr.has_active = false;

    if (s_mgr.lock == NULL) {
        s_mgr.lock = xSemaphoreCreateMutex();
    }
}

void mode_manager_register(drive_mode_id_t id, drive_mode_t mode)
{
    if (id >= DRIVE_MODE_COUNT) {
        ESP_LOGE(TAG, "register: invalid mode id %d", id);
        return;
    }

    s_mgr.modes[id] = mode;
    s_mgr.registered[id] = true;
    ESP_LOGI(TAG, "registered mode '%s' as id %d", mode.name, id);
}

bool mode_manager_switch_to(drive_mode_id_t id)
{
    if (id >= DRIVE_MODE_COUNT || !s_mgr.registered[id]) {
        ESP_LOGE(TAG, "switch_to: mode id %d not registered", id);
        return false;
    }

    // Serializes concurrent switch requests — matters once a wifi
    // handler task can call this at the same time as, say, an
    // autonomous-mode watchdog or another command source.
    xSemaphoreTake(s_mgr.lock, portMAX_DELAY);

    if (s_mgr.has_active && s_mgr.active_id == id) {
        ESP_LOGI(TAG, "already in mode '%s'", s_mgr.modes[id].name);
        xSemaphoreGive(s_mgr.lock);
        return true;
    }

    if (s_mgr.has_active) {
        drive_mode_t *current = &s_mgr.modes[s_mgr.active_id];
        ESP_LOGI(TAG, "stopping mode '%s'", current->name);
        current->stop(current->ctx);  // blocks until fully torn down
    }

    drive_mode_t *next = &s_mgr.modes[id];
    ESP_LOGI(TAG, "starting mode '%s'", next->name);
    next->start(next->ctx, &s_mgr.driver);

    s_mgr.active_id = id;
    s_mgr.has_active = true;

    xSemaphoreGive(s_mgr.lock);
    return true;
}

const char *mode_manager_current_name(void)
{
    return s_mgr.has_active ? s_mgr.modes[s_mgr.active_id].name : "none";
}

bool mode_manager_find(const char *name, drive_mode_id_t *out_id)
{
    for (int i = 0; i < DRIVE_MODE_COUNT; i++) {
        if (s_mgr.registered[i] && strcmp(s_mgr.modes[i].name, name) == 0) {
            *out_id = (drive_mode_id_t)i;
            return true;
        }
    }
    return false;
}
