#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "mqtt_client.h"
#include "battery.h"
#include "telemetry.h"

#define TAG "GAS_METER"
#define DEVICE "esp32s2_gas_meter"
#define TOPIC(id) "gas-meter/" DEVICE "_" id "/state"
#define CONFIG_TOPIC "homeassistant/device/" DEVICE "/config"
#define SENSOR(id) "\"p\":\"sensor\",\"unique_id\":\"" DEVICE "_" id "\",\"state_topic\":\"" TOPIC(id) "\""
#define DIAGNOSTIC(id, name, unit) \
    ",\"" id "\":{\"p\":\"sensor\",\"name\":\"" name "\",\"unique_id\":\"" DEVICE "_" id "\"," \
    "\"entity_category\":\"diagnostic\",\"state_topic\":\"" TOPIC("diagnostics") "\"," \
    "\"value_template\":\"{{ value_json." id " }}\"" unit "}"
#define MILLIS ",\"unit_of_measurement\":\"ms\""
#define INCREASING ",\"state_class\":\"total_increasing\""
#define DURATION INCREASING ",\"device_class\":\"duration\",\"unit_of_measurement\":\"s\""

static const char discovery[] =
    "{\"dev\":{\"ids\":[\"" DEVICE "\"],\"name\":\"Gas Meter\",\"mdl\":\"MDL1\",\"mf\":\"Yevhen Kochuiev\"},"
    "\"o\":{\"name\":\"ESP-IDF\"},\"cmps\":{"
    "\"counter\":{" SENSOR("sensor") ",\"name\":\"Pulses\",\"state_class\":\"total_increasing\",\"unit_of_measurement\":\"pulses\"},"
    "\"battery\":{" SENSOR("battery") ",\"device_class\":\"battery\",\"unit_of_measurement\":\"%\"},"
    "\"battery_voltage\":{" SENSOR("battery_voltage") ",\"name\":\"Battery Voltage\",\"device_class\":\"voltage\","
    "\"unit_of_measurement\":\"V\",\"entity_category\":\"diagnostic\"},"
    "\"wifi_rssi\":{" SENSOR("rssi") ",\"device_class\":\"signal_strength\",\"unit_of_measurement\":\"dBm\",\"entity_category\":\"diagnostic\"},"
    "\"hang_cnt\":{" SENSOR("hang_cnt") ",\"name\":\"ULP Hanged\",\"state_class\":\"total\","
    "\"unit_of_measurement\":\"times\",\"entity_category\":\"diagnostic\"}"
    DIAGNOSTIC("heartbeat", "ULP Heartbeat", "")
    DIAGNOSTIC("traps", "ULP Trap Count", "")
    DIAGNOSTIC("failures", "ULP Recovery Failures", "")
    DIAGNOSTIC("recovery", "ULP Recovery", "")
    DIAGNOSTIC("wake", "Wakeup Cause", "")
    DIAGNOSTIC("reset", "Reset Reason", "")
    DIAGNOSTIC("gpio", "GPIO Level", "")
    DIAGNOSTIC("wifi_ms", "Wi-Fi Connection Time", MILLIS)
    DIAGNOSTIC("wifi_reason", "Last Wi-Fi Disconnect Reason", "")
    DIAGNOSTIC("wifi_failures", "Wi-Fi Connection Failures", INCREASING)
    DIAGNOSTIC("mqtt_failures", "MQTT Failures", INCREASING)
    DIAGNOSTIC("consecutive_failures", "Consecutive Reporting Failures", "")
    DIAGNOSTIC("active_ms", "Previous Active Time", MILLIS)
    DIAGNOSTIC("uptime_s", "Device Uptime", DURATION)
    DIAGNOSTIC("ulp_uptime_s", "ULP Uptime", DURATION)
    DIAGNOSTIC("wakeups", "Wakeup Count", INCREASING)
    DIAGNOSTIC("total_active_s", "Total Active Time", DURATION)
    DIAGNOSTIC("nvs_errors", "NVS Error Count", "")
    "}}";

static RTC_DATA_ATTR uint8_t channel;
static RTC_DATA_ATTR uint8_t bssid[6];
static RTC_DATA_ATTR time_t next_discovery;
static RTC_DATA_ATTR uint8_t wifi_reason;

enum { GOT_IP = BIT0, DISCONNECTED = BIT1, SENT = BIT2, FAILED = BIT3 };
static EventGroupHandle_t events;
static uint8_t disconnect_reason;
static int8_t rssi;
static uint32_t wifi_ms;
static float voltage;
static bool battery_valid;
static bool send_discovery;

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == IP_EVENT) {
        xEventGroupSetBits(events, GOT_IP);
    } else {
        disconnect_reason = ((wifi_event_sta_disconnected_t *)data)->reason;
        xEventGroupSetBits(events, DISCONNECTED);
    }
}

static void record_disconnect(void)
{
    wifi_reason = disconnect_reason;
    ESP_LOGW(TAG, "Wi-Fi disconnected: reason %u", wifi_reason);
}

static TickType_t wifi_wait(int64_t deadline, int64_t limit_ms)
{
    int64_t remaining_ms = (deadline - esp_timer_get_time()) / 1000;
    if (remaining_ms <= 0) {
        return 0;
    }
    return pdMS_TO_TICKS(remaining_ms < limit_ms ? remaining_ms : limit_ms);
}

static esp_err_t connect_wifi(int64_t deadline)
{
    wifi_config_t config = {
        .sta = {
            .ssid = CONFIG_PROJECT_WIFI_SSID,
            .password = CONFIG_PROJECT_WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    esp_err_t err = ESP_ERR_TIMEOUT;
    for (int attempt = 1; attempt <= 3; ++attempt) {
        if (!wifi_wait(deadline, 10000)) {
            return ESP_ERR_TIMEOUT;
        }
        bool cached = attempt == 1 && channel != 0;
        config.sta.channel = cached ? channel : 0;
        config.sta.bssid_set = cached;
        if (cached) {
            memcpy(config.sta.bssid, bssid, sizeof(bssid));
        }
        ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_STA, &config), TAG, "Station configuration");
        xEventGroupClearBits(events, GOT_IP | DISCONNECTED);
        err = esp_wifi_connect();
        if (err != ESP_OK) {
            channel = 0;
            ESP_LOGW(TAG, "Wi-Fi attempt %d: %s", attempt, esp_err_to_name(err));
            continue;
        }
        EventBits_t bits = xEventGroupWaitBits(events, GOT_IP | DISCONNECTED, pdTRUE, pdFALSE,
                                              wifi_wait(deadline, cached ? 3000 : 7000));
        if ((bits & GOT_IP) && !(bits & DISCONNECTED)) {
            wifi_ap_record_t ap;
            ESP_RETURN_ON_ERROR(esp_wifi_sta_get_ap_info(&ap), TAG, "AP information");
            channel = ap.primary;
            memcpy(bssid, ap.bssid, sizeof(bssid));
            rssi = ap.rssi;
            return ESP_OK;
        }
        channel = 0;
        if (bits & DISCONNECTED) {
            record_disconnect();
            err = ESP_ERR_WIFI_NOT_CONNECT;
            continue;
        }
        ESP_LOGW(TAG, "Wi-Fi attempt %d (%s) timed out waiting for IP", attempt, cached ? "cached" : "scan");
        err = ESP_ERR_TIMEOUT;
        if (attempt < 3 && wifi_wait(deadline, 500)) {
            ESP_RETURN_ON_ERROR(esp_wifi_disconnect(), TAG, "Cancel Wi-Fi connection");
            // Drain the intentional disconnect before starting the next attempt.
            xEventGroupWaitBits(events, DISCONNECTED, pdTRUE, pdFALSE, wifi_wait(deadline, 500));
        }
    }
    return err;
}

// Only the MQTT event task touches the pending QoS 1 message IDs.
static int pending[7];
static size_t pending_count;

static bool queue_message(esp_mqtt_client_handle_t client, const char *topic, const char *value)
{
    if (pending_count >= sizeof(pending) / sizeof(pending[0])) {
        ESP_LOGE(TAG, "Too many pending messages");
        return false;
    }
    // Publish the batch together instead of waiting a broker round trip per message.
    int id = esp_mqtt_client_publish(client, topic, value, 0, 1, 1);
    if (id < 0) {
        ESP_LOGE(TAG, "Cannot publish %s: %d", topic, id);
        return false;
    }
    pending[pending_count++] = id;
    return true;
}

static bool queue_report(esp_mqtt_client_handle_t client, const report_t *report)
{
    char payload[640];
    const diagnostics_t *d = &report->diagnostics;
    if (send_discovery && !queue_message(client, CONFIG_TOPIC, discovery)) {
        return false;
    }
    if (report->checkpointed) {
        snprintf(payload, sizeof(payload), "%" PRIu32, report->count);
        if (!queue_message(client, TOPIC("sensor"), payload)) {
            return false;
        }
    }
    snprintf(payload, sizeof(payload), "%" PRIu32, d->hangs);
    if (!queue_message(client, TOPIC("hang_cnt"), payload)) {
        return false;
    }
    snprintf(payload, sizeof(payload), "%d", rssi);
    if (!queue_message(client, TOPIC("rssi"), payload)) {
        return false;
    }
    snprintf(payload, sizeof(payload), "%.2f", lifepo4_voltage_to_percent(voltage));
    if (!queue_message(client, TOPIC("battery"), battery_valid ? payload : "None")) {
        return false;
    }
    snprintf(payload, sizeof(payload), "%.2f", voltage);
    if (!queue_message(client, TOPIC("battery_voltage"), battery_valid ? payload : "None")) {
        return false;
    }
    int len = snprintf(payload, sizeof(payload),
        "{\"heartbeat\":%" PRIu32 ",\"traps\":%" PRIu32 ",\"failures\":%" PRIu32
        ",\"nvs_errors\":%" PRIu32 ",\"wifi_ms\":%" PRIu32 ",\"active_ms\":%" PRIu32
        ",\"uptime_s\":%" PRIu32 ",\"ulp_uptime_s\":%" PRIu32
        ",\"wakeups\":%" PRIu32 ",\"total_active_s\":%" PRIu32
        ",\"wifi_reason\":%u,\"wifi_failures\":%" PRIu32
        ",\"mqtt_failures\":%" PRIu32 ",\"consecutive_failures\":%" PRIu32
        ",\"gpio\":\"%s\",\"wake\":\"%s\",\"reset\":\"%s\",\"recovery\":\"%s\"}",
        report->heartbeat, d->traps, d->failures, d->nvs_errors, wifi_ms, d->active_ms,
        report->uptime_s, report->ulp_uptime_s, report->wakeups, report->total_active_s,
        wifi_reason, report->wifi_failures, report->mqtt_failures, report->consecutive_failures,
        report->gpio == 0 ? "LOW" : report->gpio == 1 ? "HIGH" : "UNKNOWN",
        report->wake, report->reset, report->recovery);
    return len > 0 && (size_t)len < sizeof(payload) && queue_message(client, TOPIC("diagnostics"), payload);
}

static void mqtt_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    esp_mqtt_event_handle_t event = data;
    if (id == MQTT_EVENT_CONNECTED) {
        pending_count = 0;
        if (!queue_report(event->client, arg)) {
            xEventGroupSetBits(events, FAILED);
        }
    } else if (id == MQTT_EVENT_PUBLISHED) {
        for (size_t i = 0; i < pending_count; ++i) {
            if (pending[i] == event->msg_id) {
                pending[i] = pending[--pending_count];
                if (pending_count == 0) {
                    xEventGroupSetBits(events, SENT);
                }
                break;
            }
        }
    } else if (id == MQTT_EVENT_ERROR) {
        const esp_mqtt_error_codes_t *error = event->error_handle;
        if (error && error->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED) {
            ESP_LOGE(TAG, "MQTT broker refused connection: code %d", error->connect_return_code);
        } else if (error && error->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT) {
            ESP_LOGE(TAG, "MQTT transport: %s, TLS %d, socket errno %d",
                     esp_err_to_name(error->esp_tls_last_esp_err), error->esp_tls_stack_err,
                     error->esp_transport_sock_errno);
        } else {
            ESP_LOGE(TAG, "MQTT client error");
        }
        xEventGroupSetBits(events, FAILED);
    } else if (id == MQTT_EVENT_DISCONNECTED) {
        xEventGroupSetBits(events, FAILED);
    }
}

static esp_err_t send_mqtt(const report_t *report)
{
    esp_mqtt_client_config_t config = {
        .broker.address.uri = CONFIG_PROJECT_MQTT_URI,
        .session.protocol_ver = MQTT_PROTOCOL_V_3_1_1,
        .credentials.username = CONFIG_PROJECT_MQTT_USER_NAME,
        .credentials.authentication.password = CONFIG_PROJECT_MQTT_PASSWORD,
        .network.disable_auto_reconnect = true,
        .network.timeout_ms = 4000,
    };
    esp_mqtt_client_handle_t client = esp_mqtt_client_init(&config);
    if (!client) {
        return ESP_FAIL;
    }
    esp_err_t err = esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, mqtt_event, (void *)report);
    if (err == ESP_OK) {
        err = esp_mqtt_client_start(client);
    }
    if (err == ESP_OK) {
        EventBits_t bits = xEventGroupWaitBits(events, SENT | FAILED | DISCONNECTED, pdFALSE, pdFALSE,
                                              pdMS_TO_TICKS(5000));
        if (!(bits & SENT)) {
            if (bits & DISCONNECTED) {
                record_disconnect();
                err = ESP_ERR_WIFI_NOT_CONNECT;
            } else if (bits & FAILED) {
                ESP_LOGE(TAG, "MQTT failed or disconnected before all acknowledgments");
                err = ESP_FAIL;
            } else {
                ESP_LOGE(TAG, "MQTT connection or acknowledgment timeout (5 s)");
                err = ESP_ERR_TIMEOUT;
            }
        }
        esp_mqtt_client_stop(client);
    }
    esp_mqtt_client_destroy(client);
    return err;
}

static esp_err_t start_wifi(void)
{
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "Netif");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "Event loop");
    if (!esp_netif_create_default_wifi_sta()) {
        return ESP_ERR_NO_MEM;
    }
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&cfg), TAG, "Wi-Fi initialization");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "Wi-Fi storage");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "Station mode");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL), TAG, "IP handler");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, wifi_event, NULL), TAG, "Wi-Fi handler");
    return esp_wifi_start();
}

report_result_t publish_report(const report_t *report)
{
    time_t now = time(NULL);
    send_discovery = report->manual || now >= next_discovery;
    battery_valid = read_battery_voltage(&voltage) == ESP_OK;
    int64_t start = esp_timer_get_time();
    events = xEventGroupCreate();
    report_result_t failure = REPORT_WIFI_FAILED;
    esp_err_t err = events ? start_wifi() : ESP_ERR_NO_MEM;
    if (err == ESP_OK) {
        err = connect_wifi(start + 10000000);
        if (err == ESP_OK) {
            wifi_ms = (esp_timer_get_time() - start) / 1000;
            err = send_mqtt(report);
            if (err != ESP_ERR_WIFI_NOT_CONNECT) {
                failure = REPORT_MQTT_FAILED;
            }
        }
        ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_stop());
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s report failed: %s", failure == REPORT_WIFI_FAILED ? "Wi-Fi" : "MQTT",
                 esp_err_to_name(err));
        return failure;
    }
    if (send_discovery) {
        next_discovery = now + 86400;
    }
    return REPORT_OK;
}
