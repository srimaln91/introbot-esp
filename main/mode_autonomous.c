#include "mode_autonomous.h"

#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "pins.h"

static const char *TAG = "MODE_AUTO";

#define OBSTACLE_THRESHOLD_CM 50
#define BACKUP_MS             500
#define TURN_MS               1000
#define LOOP_DELAY_MS         50

// 4096 was not enough: floating-point ESP_LOGx formatting (e.g. "%.2f")
// is heavy on stack by itself, and this task's call chain also nests
// through get_front_distance/scan_sides -> iot_servo_* -> ultrasonic
// timing loops -> more logging. That combination overflowed the stack
// and corrupted a return address, producing an InstructionFetchError
// panic rather than a clean "stack overflow" message. 8192 gives
// headroom; if you still see crashes, raise this further and/or enable
// FreeRTOS stack overflow checking (menuconfig: Component config ->
// FreeRTOS -> Kernel -> "Check for stack overflow" -> Method 2) so a
// real overflow reports cleanly instead of panicking somewhere random.
#define AUTONOMOUS_TASK_STACK_SIZE 8192

// This mode's own instance data. Everything the running task needs lives
// here, not in globals — if you ever wanted two autonomous instances
// (unlikely, but the pattern should support it) you'd just create two
// of these instead of touching this file.
typedef struct {
    const vehicle_driver_t *driver;
    TaskHandle_t task_handle;
    volatile bool stop_requested;
    SemaphoreHandle_t stopped_sem;
} autonomous_ctx_t;

// One statically-allocated instance for now. mode_autonomous_create()
// hands out a drive_mode_t pointing at this; that's fine as long as only
// one autonomous mode instance ever exists at a time in this program.
static autonomous_ctx_t s_ctx = {0};

static float read_ultrasonic_cm(void)
{
    gpio_set_level(USS_TRIG, 0);
    ets_delay_us(2);

    gpio_set_level(USS_TRIG, 1);
    ets_delay_us(10);
    gpio_set_level(USS_TRIG, 0);

    int64_t start_wait = esp_timer_get_time();
    while (gpio_get_level(USS_ECHO) == 0) {
        if ((esp_timer_get_time() - start_wait) > 50000) {
            ESP_LOGE(TAG, "Timeout waiting for Echo HIGH");
            return -1.0f;
        }
    }

    int64_t echo_start = esp_timer_get_time();
    while (gpio_get_level(USS_ECHO) == 1) {
        if ((esp_timer_get_time() - echo_start) > 50000) {
            ESP_LOGE(TAG, "Timeout waiting for Echo LOW (out of range)");
            return -1.0f;
        }
    }

    int64_t echo_end = esp_timer_get_time();
    int64_t duration = echo_end - echo_start;
    return (duration * 0.0343f) / 2.0f;
}

static float read_ultrasonic_cm(void)
{
    gpio_set_level(USS_TRIG, 0);
    ets_delay_us(2);

    gpio_set_level(USS_TRIG, 1);
    ets_delay_us(10);
    gpio_set_level(USS_TRIG, 0);

    int64_t start_wait = esp_timer_get_time();
    while (gpio_get_level(USS_ECHO) == 0) {
        if ((esp_timer_get_time() - start_wait) > 50000) {
            ESP_LOGE(TAG, "Timeout waiting for Echo HIGH");
            return -1.0f;
        }
    }

    int64_t echo_start = esp_timer_get_time();
    while (gpio_get_level(USS_ECHO) == 1) {
        if ((esp_timer_get_time() - echo_start) > 50000) {
            ESP_LOGE(TAG, "Timeout waiting for Echo LOW (out of range)");
            return -1.0f;
        }
    }

    int64_t echo_end = esp_timer_get_time();
    int64_t duration = echo_end - echo_start;
    return (duration * 0.0343f) / 2.0f;
}


static float get_left_distance(hbridge_ctx_t *self)
{
    iot_servo_write_angle(self->servo, 180);
    vTaskDelay(pdMS_TO_TICKS(300));

    float dist = read_ultrasonic_cm();
    ESP_LOGI(TAG, "left distance: %.2f cm", dist);

    iot_servo_write_angle(self->servo, 90);
    vTaskDelay(pdMS_TO_TICKS(300));

    return dist;
}

static float get_right_distance(hbridge_ctx_t *self)
{
    iot_servo_write_angle(self->servo, 0);
    vTaskDelay(pdMS_TO_TICKS(300));

    float dist = read_ultrasonic_cm();
    ESP_LOGI(TAG, "right distance: %.2f cm", dist);

    iot_servo_write_angle(self->servo, 90);
    vTaskDelay(pdMS_TO_TICKS(300));

    return dist;
}

static obstacle_distance hbridge_scan_sides(void *ctx)
{
    hbridge_ctx_t *self = (hbridge_ctx_t *)ctx;
    obstacle_distance dist;

    dist.left = get_left_distance(self);
    dist.right = get_right_distance(self);

    // A timeout (-1.0) means "no echo" = open space, not a wall at 0 cm.
    // Map invalid readings to a large distance so the turn decision
    // favours the genuinely open side.
    if (dist.left <= 0)  dist.left = 999.0f;
    if (dist.right <= 0) dist.right = 999.0f;

    return dist;
}

static void autonomous_task(void *arg)
{
    autonomous_ctx_t *self = (autonomous_ctx_t *)arg;
    const vehicle_driver_t *drv = self->driver;

    ESP_LOGI(TAG, "autonomous mode started");

    while (!self->stop_requested) {
        float distance = drv->get_front_distance(drv->ctx);

        // >0 rejects the -1.0 "timeout / no echo" reading from the driver
        if (distance > 0 && distance < OBSTACLE_THRESHOLD_CM) {
            drv->stop(drv->ctx);

            // Back up a bit to give space for the pivot turn.
            drv->backward(drv->ctx);
            vTaskDelay(pdMS_TO_TICKS(BACKUP_MS));
            drv->stop(drv->ctx);

            if (self->stop_requested) {
                break;
            }

            obstacle_distance dist = drv->scan_sides(drv->ctx);
            if (dist.right < dist.left) {
                drv->turn_left(drv->ctx);
            } else {
                drv->turn_right(drv->ctx);
            }

            // Let the pivot turn complete.
            vTaskDelay(pdMS_TO_TICKS(TURN_MS));
            drv->stop(drv->ctx);

            if (self->stop_requested) {
                break;
            }
        }

        drv->forward(drv->ctx);
        vTaskDelay(pdMS_TO_TICKS(LOOP_DELAY_MS));
    }

    // Always leave the vehicle stopped when this mode exits, whether it
    // exited because of an obstacle-handling break or a stop() request.
    drv->stop(drv->ctx);
    ESP_LOGI(TAG, "autonomous mode stopped");
    ESP_LOGI(TAG, "stack high water mark: %u words free",
             (unsigned)uxTaskGetStackHighWaterMark(NULL));

    xSemaphoreGive(self->stopped_sem);
    vTaskDelete(NULL);
}

static void autonomous_start(void *ctx, const vehicle_driver_t *driver)
{
    autonomous_ctx_t *self = (autonomous_ctx_t *)ctx;

    self->driver = driver;
    self->stop_requested = false;

    if (self->stopped_sem == NULL) {
        self->stopped_sem = xSemaphoreCreateBinary();
    }

    xTaskCreate(autonomous_task, "autonomous_mode", AUTONOMOUS_TASK_STACK_SIZE, self, 5, &self->task_handle);
}

static void autonomous_stop(void *ctx)
{
    autonomous_ctx_t *self = (autonomous_ctx_t *)ctx;

    if (self->task_handle == NULL) {
        return;  // not running — nothing to do
    }

    self->stop_requested = true;

    // Block until the task has actually torn itself down. This is what
    // lets a mode manager call stop() then immediately start() a
    // different mode without a race over who owns the driver.
    xSemaphoreTake(self->stopped_sem, portMAX_DELAY);
    self->task_handle = NULL;
}

drive_mode_t mode_autonomous_create(void)
{
    return (drive_mode_t){
        .ctx   = &s_ctx,
        .name  = "autonomous",
        .start = autonomous_start,
        .stop  = autonomous_stop,
    };
}
