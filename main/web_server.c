#include "web_server.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "mode_autonomous.h"
#include "mode_manager.h"
#include "mode_manual.h"
#include "obstacle_sensor.h"
#include "telemetry.h"

static const char *TAG = "WEB";

#define WS_MAX_FRAME          64
#define MAX_CLIENTS           7
#define STATUS_LEN            320
#define TELEMETRY_PERIOD_MS   200

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

static httpd_handle_t s_server = NULL;
static QueueHandle_t s_switch_queue = NULL;

static int build_status(char *buf, size_t len)
{
    telemetry_t tm;
    telemetry_get(&tm);
    int64_t now = esp_timer_get_time();

    const char *sensor = "ok";
    char dist[16] = "null";
    if (tm.distance_us == 0) {
        sensor = "none";
    } else if (tm.distance_cm == OBSTACLE_SENSOR_NO_RESPONSE) {
        sensor = "no_response";
    } else if (tm.distance_cm < 0) {
        sensor = "out_of_range";
    } else {
        snprintf(dist, sizeof(dist), "%.1f", tm.distance_cm);
    }
    long age_ms = tm.distance_us ? (long)((now - tm.distance_us) / 1000) : -1;

    char scan[64] = "null";
    if (tm.scan_us) {
        snprintf(scan, sizeof(scan), "{\"l\":%.1f,\"r\":%.1f,\"age_ms\":%ld}",
                 tm.scan_left_cm, tm.scan_right_cm, (long)((now - tm.scan_us) / 1000));
    }

    return snprintf(buf, len,
        "{\"mode\":\"%s\",\"action\":\"%s\",\"servo\":%.0f,"
        "\"dist\":%s,\"dist_angle\":%.0f,\"sensor\":\"%s\",\"age_ms\":%ld,"
        "\"scan\":%s,\"threshold\":%d}",
        mode_manager_current_name(), tm.action, tm.servo_angle,
        dist, tm.distance_angle, sensor, age_ms, scan, AUTONOMOUS_OBSTACLE_CM);
}

static esp_err_t ws_send_text(httpd_handle_t hd, int fd, const char *text)
{
    httpd_ws_frame_t frame = {
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)text,
        .len = strlen(text),
    };
    return httpd_ws_send_frame_async(hd, fd, &frame);
}

// Runs on the httpd task via httpd_queue_work().
static void broadcast_status(void *arg)
{
    size_t count = MAX_CLIENTS;
    int fds[MAX_CLIENTS];
    if (httpd_get_client_list(s_server, &count, fds) != ESP_OK) {
        return;
    }

    char status[STATUS_LEN];
    bool built = false;
    for (size_t i = 0; i < count; i++) {
        if (httpd_ws_get_fd_info(s_server, fds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
            if (!built) {
                build_status(status, sizeof(status));
                built = true;
            }
            ws_send_text(s_server, fds[i], status);
        }
    }
}

static void telemetry_timer_cb(void *arg)
{
    httpd_queue_work(s_server, broadcast_status, NULL);
}

// Switching modes blocks until the old mode has torn down; the autonomous
// mode can take ~1.5 s if it is mid-scan. Doing that on the httpd task would
// freeze every client, so switches are handed to this worker instead.
static void mode_switch_task(void *arg)
{
    drive_mode_id_t id;
    for (;;) {
        if (xQueueReceive(s_switch_queue, &id, portMAX_DELAY) == pdTRUE) {
            mode_manager_switch_to(id);
            httpd_queue_work(s_server, broadcast_status, NULL);
        }
    }
}

static manual_cmd_t parse_cmd(char c)
{
    switch (c) {
    case 'f': return MANUAL_CMD_FORWARD;
    case 'b': return MANUAL_CMD_BACKWARD;
    case 'l': return MANUAL_CMD_LEFT;
    case 'r': return MANUAL_CMD_RIGHT;
    default:  return MANUAL_CMD_STOP;
    }
}

static void handle_message(httpd_req_t *req, char *msg)
{
    if (msg[0] == 'd' && msg[1] == ' ' && msg[2] != '\0') {
        int speed = 50;
        sscanf(msg + 3, "%*c %d", &speed);
        if (speed < 0) speed = 0;
        mode_manual_command(parse_cmd(msg[2]), (uint8_t)speed);
    } else if (msg[0] == 'm' && msg[1] == ' ') {
        drive_mode_id_t id;
        if (mode_manager_find(msg + 2, &id)) {
            xQueueOverwrite(s_switch_queue, &id);
        } else {
            ESP_LOGW(TAG, "unknown mode '%s'", msg + 2);
        }
    } else if (msg[0] == '?') {
        char status[STATUS_LEN];
        build_status(status, sizeof(status));
        ws_send_text(req->handle, httpd_req_to_sockfd(req), status);
    }
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        ESP_LOGI(TAG, "websocket client connected (fd %d)", httpd_req_to_sockfd(req));
        return ESP_OK;
    }

    httpd_ws_frame_t frame = {0};
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);  // length only
    if (err != ESP_OK) {
        return err;
    }
    if (frame.type != HTTPD_WS_TYPE_TEXT || frame.len == 0) {
        return ESP_OK;
    }
    if (frame.len >= WS_MAX_FRAME) {
        ESP_LOGW(TAG, "dropping oversized frame (%u bytes)", (unsigned)frame.len);
        return ESP_FAIL;  // closes the socket
    }

    char buf[WS_MAX_FRAME];
    frame.payload = (uint8_t *)buf;
    err = httpd_ws_recv_frame(req, &frame, frame.len);
    if (err != ESP_OK) {
        return err;
    }
    buf[frame.len] = '\0';

    handle_message(req, buf);
    return ESP_OK;
}

static esp_err_t index_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    // EMBED_TXTFILES appends a NUL terminator; don't send it.
    return httpd_resp_send(req, index_html_start, index_html_end - index_html_start - 1);
}

void web_server_start(void)
{
    s_switch_queue = xQueueCreate(1, sizeof(drive_mode_id_t));
    xTaskCreate(mode_switch_task, "mode_switch", 4096, NULL, 5, NULL);

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_open_sockets = MAX_CLIENTS;
    config.lru_purge_enable = true;  // a phone that vanished mustn't lock others out

    ESP_ERROR_CHECK(httpd_start(&s_server, &config));

    static const httpd_uri_t index_uri = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = index_handler,
    };
    static const httpd_uri_t ws_uri = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = ws_handler,
        .is_websocket = true,
    };
    httpd_register_uri_handler(s_server, &index_uri);
    httpd_register_uri_handler(s_server, &ws_uri);

    const esp_timer_create_args_t timer_args = {
        .callback = telemetry_timer_cb,
        .name = "telemetry_push",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, TELEMETRY_PERIOD_MS * 1000));

    ESP_LOGI(TAG, "web server started on port 80");
}
