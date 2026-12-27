#include "wifi_prov.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_srp.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "mdns.h"
#include "network_provisioning/manager.h"
#include "network_provisioning/scheme_ble.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

static const char *TAG = "WIFI_PROV";

// Holding the on-board BOOT button during reset wipes stored credentials.
#define REPROVISION_GPIO GPIO_NUM_0

#define SRP_SALT_LEN 16

// Stored credentials that fail authentication this many times in a row
// (i.e. a wrong password, not an unreachable router) are wiped and the
// robot reboots into BLE provisioning.
#define MAX_AUTH_FAILURES 5

static volatile bool s_connected = false;
static bool s_provisioning = false;
static int s_auth_failures = 0;
static bool s_mdns_started = false;

static void start_mdns(void)
{
    if (s_mdns_started) {
        return;
    }
    if (mdns_init() != ESP_OK) {
        ESP_LOGW(TAG, "mDNS init failed; use the IP address instead");
        return;
    }
    mdns_hostname_set(CONFIG_INTROBOT_HOSTNAME);
    mdns_instance_name_set("IntroBot");
    mdns_service_add(NULL, "_http", "_tcp", 80, NULL, 0);
    s_mdns_started = true;
    ESP_LOGI(TAG, "mDNS: http://%s.local/", CONFIG_INTROBOT_HOSTNAME);
}

static void event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == NETWORK_PROV_EVENT) {
        switch (id) {
        case NETWORK_PROV_START:
            s_provisioning = true;
            ESP_LOGI(TAG, "provisioning started — open the ESP BLE Prov app");
            break;
        case NETWORK_PROV_WIFI_CRED_RECV: {
            wifi_sta_config_t *cfg = (wifi_sta_config_t *)data;
            ESP_LOGI(TAG, "received credentials for SSID '%s'", (const char *)cfg->ssid);
            break;
        }
        case NETWORK_PROV_WIFI_CRED_FAIL: {
            network_prov_wifi_sta_fail_reason_t *reason = (network_prov_wifi_sta_fail_reason_t *)data;
            ESP_LOGE(TAG, "provisioning failed: %s — retry from the app",
                     (*reason == NETWORK_PROV_WIFI_STA_AUTH_ERROR) ? "wrong password" : "AP not found");
            network_prov_mgr_reset_wifi_sm_state_on_failure();
            break;
        }
        case NETWORK_PROV_WIFI_CRED_SUCCESS:
            ESP_LOGI(TAG, "provisioning successful");
            break;
        case NETWORK_PROV_END:
            s_provisioning = false;
            network_prov_mgr_deinit();  // also releases BLE memory
            break;
        default:
            break;
        }
    } else if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_STA_START) {
            esp_wifi_connect();
        } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            s_connected = false;
            wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)data;

            if (s_provisioning) {
                // The provisioning manager reports the failure to the app
                // and retries with whatever credentials the app sends
                // next. Reconnecting here as well would keep the driver
                // busy and make the app's retries fail (0x3006).
                return;
            }

            bool auth_error = ev->reason == WIFI_REASON_AUTH_FAIL ||
                              ev->reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT ||
                              ev->reason == WIFI_REASON_HANDSHAKE_TIMEOUT;
            s_auth_failures = auth_error ? s_auth_failures + 1 : 0;

            if (s_auth_failures >= MAX_AUTH_FAILURES) {
                ESP_LOGE(TAG, "stored Wi-Fi password rejected %d times — clearing it and "
                              "rebooting into BLE provisioning", s_auth_failures);
                esp_wifi_restore();  // erases the stored station config
                esp_restart();
            }

            ESP_LOGW(TAG, "disconnected (reason %d)%s, reconnecting...", ev->reason,
                     auth_error ? " — authentication failed" : "");
            esp_wifi_connect();
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "connected, IP " IPSTR " — open http://" IPSTR "/",
                 IP2STR(&event->ip_info.ip), IP2STR(&event->ip_info.ip));
        s_connected = true;
        s_auth_failures = 0;
        // Modem sleep adds 100ms+ of jitter to every WebSocket frame, which
        // makes manual driving feel laggy. Fails harmlessly while BLE is
        // still up (coexistence needs modem sleep); retried on next connect.
        esp_wifi_set_ps(WIFI_PS_NONE);
        start_mdns();
    }
}

static bool reprovision_requested(void)
{
    gpio_config_t conf = {
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = 1ULL << REPROVISION_GPIO,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&conf);
    vTaskDelay(pdMS_TO_TICKS(10));
    return gpio_get_level(REPROVISION_GPIO) == 0;
}

void wifi_prov_start(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_event_handler_register(NETWORK_PROV_EVENT, ESP_EVENT_ANY_ID, event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, event_handler, NULL));

    esp_netif_t *netif = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(netif, CONFIG_INTROBOT_HOSTNAME);

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    network_prov_mgr_config_t prov_cfg = {
        .scheme = network_prov_scheme_ble,
        .scheme_event_handler = NETWORK_PROV_SCHEME_BLE_EVENT_HANDLER_FREE_BTDM,
    };
    ESP_ERROR_CHECK(network_prov_mgr_init(prov_cfg));

    if (reprovision_requested()) {
        ESP_LOGW(TAG, "BOOT held at reset — clearing stored Wi-Fi credentials");
        network_prov_mgr_reset_wifi_provisioning();
    }

    bool provisioned = false;
    ESP_ERROR_CHECK(network_prov_mgr_is_wifi_provisioned(&provisioned));

    if (!provisioned) {
        uint8_t mac[6];
        esp_wifi_get_mac(WIFI_IF_STA, mac);
        char service_name[16];
        snprintf(service_name, sizeof(service_name), "PROV_%02X%02X%02X", mac[3], mac[4], mac[5]);

        // Security 2 (SRP6a). The salt/verifier are derived on-device from the
        // menuconfig password, so changing the password is just a rebuild.
        // Only runs when unprovisioned; the buffers must outlive the
        // provisioning session, so they are intentionally never freed.
        static network_prov_security2_params_t sec2 = {0};
        char *salt = NULL, *verifier = NULL;
        int verifier_len = 0;
        const char *user = CONFIG_INTROBOT_PROV_USERNAME;
        const char *pass = CONFIG_INTROBOT_PROV_PASSWORD;
        ESP_ERROR_CHECK(esp_srp_gen_salt_verifier(user, strlen(user), pass, strlen(pass),
                                                  &salt, SRP_SALT_LEN, &verifier, &verifier_len));
        sec2.salt = salt;
        sec2.salt_len = SRP_SALT_LEN;
        sec2.verifier = verifier;
        sec2.verifier_len = verifier_len;

        ESP_LOGI(TAG, "not provisioned: advertising '%s' (user '%s', password '%s')",
                 service_name, user, pass);
        ESP_ERROR_CHECK(network_prov_mgr_start_provisioning(
            NETWORK_PROV_SECURITY_2, &sec2, service_name, NULL));
    } else {
        ESP_LOGI(TAG, "already provisioned, connecting");
        network_prov_mgr_deinit();
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_start());
    }
}

bool wifi_prov_is_connected(void)
{
    return s_connected;
}
