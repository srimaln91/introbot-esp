#include "mode_manual.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "telemetry.h"

static const char *TAG = "MODE_MANUAL";

typedef struct {
    const vehicle_driver_t *driver;
    SemaphoreHandle_t lock;      // serialises commands, dead-man, and stop()
    esp_timer_handle_t deadman;
    bool active;
    manual_cmd_t last_cmd;
    int speed;                   // -1 = not yet applied
} manual_ctx_t;

static manual_ctx_t s_ctx = {0};

// Called with s_ctx.lock held.
static void halt_locked(manual_ctx_t *self)
{
    self->driver->stop(self->driver->ctx);
    self->last_cmd = MANUAL_CMD_STOP;
    telemetry_set_action("stopped");
}

static void deadman_cb(void *arg)
{
    manual_ctx_t *self = (manual_ctx_t *)arg;
    xSemaphoreTake(self->lock, portMAX_DELAY);
    if (self->active && self->last_cmd != MANUAL_CMD_STOP) {
        ESP_LOGW(TAG, "no command for %d ms, stopping", CONFIG_INTROBOT_MANUAL_DEADMAN_MS);
        halt_locked(self);
        telemetry_set_action("stopped: link lost");
    }
    xSemaphoreGive(self->lock);
}

static void manual_start(void *ctx, const vehicle_driver_t *driver)
{
    manual_ctx_t *self = (manual_ctx_t *)ctx;

    if (self->lock == NULL) {
        self->lock = xSemaphoreCreateMutex();
        const esp_timer_create_args_t args = {
            .callback = deadman_cb,
            .arg = self,
            .name = "manual_deadman",
        };
        ESP_ERROR_CHECK(esp_timer_create(&args, &self->deadman));
    }

    xSemaphoreTake(self->lock, portMAX_DELAY);
    self->driver = driver;
    self->speed = -1;
    halt_locked(self);
    self->active = true;
    xSemaphoreGive(self->lock);

    ESP_LOGI(TAG, "manual mode started");
}

static void manual_stop(void *ctx)
{
    manual_ctx_t *self = (manual_ctx_t *)ctx;
    if (self->lock == NULL) {
        return;  // never started
    }

    xSemaphoreTake(self->lock, portMAX_DELAY);
    // esp_timer_stop() does not wait for a running callback, and the
    // callback re-checks `active` under the lock, so this can't deadlock
    // or let a late dead-man touch the driver after we hand it back.
    esp_timer_stop(self->deadman);
    if (self->active) {
        halt_locked(self);
        self->active = false;
    }
    xSemaphoreGive(self->lock);

    ESP_LOGI(TAG, "manual mode stopped");
}

bool mode_manual_command(manual_cmd_t cmd, uint8_t speed)
{
    manual_ctx_t *self = &s_ctx;
    if (self->lock == NULL) {
        return false;
    }
    if (speed > 100) {
        speed = 100;
    }

    xSemaphoreTake(self->lock, portMAX_DELAY);
    if (!self->active) {
        xSemaphoreGive(self->lock);
        return false;
    }

    const vehicle_driver_t *drv = self->driver;

    if (self->speed != speed) {
        drv->set_speed(drv->ctx, speed);
        self->speed = speed;
    }

    // The UI repeats the held command as a heartbeat; only touch the
    // shift register when the direction actually changes.
    if (cmd != self->last_cmd) {
        switch (cmd) {
        case MANUAL_CMD_FORWARD:  drv->forward(drv->ctx);    telemetry_set_action("forward");       break;
        case MANUAL_CMD_BACKWARD: drv->backward(drv->ctx);   telemetry_set_action("reversing");     break;
        case MANUAL_CMD_LEFT:     drv->turn_left(drv->ctx);  telemetry_set_action("turning left");  break;
        case MANUAL_CMD_RIGHT:    drv->turn_right(drv->ctx); telemetry_set_action("turning right"); break;
        case MANUAL_CMD_STOP:
        default:                  drv->stop(drv->ctx);       telemetry_set_action("stopped");       break;
        }
        self->last_cmd = cmd;
    }

    esp_timer_stop(self->deadman);
    if (cmd != MANUAL_CMD_STOP) {
        esp_timer_start_once(self->deadman, (uint64_t)CONFIG_INTROBOT_MANUAL_DEADMAN_MS * 1000);
    }

    xSemaphoreGive(self->lock);
    return true;
}

drive_mode_t mode_manual_create(void)
{
    return (drive_mode_t){
        .ctx   = &s_ctx,
        .name  = "manual",
        .start = manual_start,
        .stop  = manual_stop,
    };
}
