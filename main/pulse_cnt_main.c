#include <stdio.h>
#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_sleep.h"
#include "nvs_flash.h"
#include "mqtt_client.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ulp_riscv.h"
#include "ulp_main.h"
#include "ulp/timing.h"
#include "driver/rtc_io.h"
#include "driver/gpio.h"

#include "battery.h"

extern const uint8_t ulp_main_bin_start[] asm("_binary_ulp_main_bin_start");
extern const uint8_t ulp_main_bin_end[]   asm("_binary_ulp_main_bin_end");

#define TAG                         "GAS_METER"

// ...existing code...

#define DEVICE_NAME                 "Gas Meter"
#define DEVICE_ID                   "esp32s2_gas_meter"
#define SENSOR_NAME                 "Gas Consumption Sensor"
#define SENSOR_ID                   "esp32s2_gas_meter_sensor"
#define BATTERY_SENSOR_ID           "esp32s2_gas_meter_battery"
#define BATTERY_VOLTAGE_SENSOR_ID   "esp32s2_gas_meter_battery_voltage"
#define RSSI_SENSOR_ID              "esp32s2_gas_meter_rssi"
#define HANG_CNT_SENSOR_ID          "esp32s2_gas_meter_hang_cnt"
#define STATE_TOPIC                 "gas-meter/" SENSOR_ID "/state"
#define CONFIG_TOPIC                "homeassistant/device/" DEVICE_ID "/config"
#define BATTERY_STATE_TOPIC         "gas-meter/" BATTERY_SENSOR_ID "/state"
#define BATTERY_VOLTAGE_STATE_TOPIC "gas-meter/" BATTERY_VOLTAGE_SENSOR_ID "/state"
#define RSSI_STATE_TOPIC            "gas-meter/" RSSI_SENSOR_ID "/state"
#define HANG_CNT_STATE_TOPIC        "gas-meter/" HANG_CNT_SENSOR_ID "/state"

static int8_t rssi_value = 0;
static uint16_t dcs_msg_id = 0;
static uint16_t st_msg_id = 0;
static uint16_t battery_msg_id = 0;
static uint16_t battery_voltage_msg_id = 0;
static uint16_t rssi_msg_id = 0;
static uint16_t hang_cnt_msg_id = 0;
static EventGroupHandle_t mqtt_event_group;
#define MQTT_PUBLISHED_DSC_MSG BIT0
#define MQTT_PUBLISHED_ST_MSG BIT1
#define MQTT_PUBLISHED_BATTERY_MSG BIT2
#define MQTT_PUBLISHED_RSSI_MSG BIT3
#define MQTT_PUBLISHED_BATTERY_VOLTAGE_MSG BIT4
#define MQTT_PUBLISHED_HANG_CNT_MSG BIT5
#define RESET_BUTTON_GPIO GPIO_NUM_0  // BOOT button on S2 Mini

static uint32_t last_ulp_heartbeat = 0;
static uint16_t hang_cnt = 0;

// ---------- Wi-Fi Connection ----------
static void wifi_connect(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    // Create default STA network interface
    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = CONFIG_PROJECT_WIFI_SSID,
            .password = CONFIG_PROJECT_WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Connecting to Wi-Fi SSID: %s", CONFIG_PROJECT_WIFI_SSID);

    const int max_retry = 20;
    int retry = 0;

    while (retry < max_retry) {
        esp_err_t err = esp_wifi_connect();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_wifi_connect() returned %d, retrying...", err);
        }

        vTaskDelay(pdMS_TO_TICKS(500)); // wait 0.5s

        // Check if IP has been assigned
        esp_netif_ip_info_t ip_info;
        if (esp_netif_get_ip_info(sta_netif, &ip_info) == ESP_OK && ip_info.ip.addr != 0) {
            // Get RSSI of connected AP
            wifi_ap_record_t ap_info;
            char ip_str[16];
            if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK) {
                esp_ip4addr_ntoa(&ip_info.ip, ip_str, sizeof(ip_str));
                ESP_LOGI(TAG, "Connected! IP: %s, RSSI: %d dBm", ip_str, ap_info.rssi);
                rssi_value = ap_info.rssi;
            } else {
                esp_ip4addr_ntoa(&ip_info.ip, ip_str, sizeof(ip_str));
                ESP_LOGI(TAG, "Connected! IP: %s, RSSI: unknown", ip_str);
            }
            return; // Wi-Fi is ready
        }

        retry++;
    }

    ESP_LOGE(TAG, "Failed to get IP after %d retries. Entering deep sleep.", max_retry);
    esp_deep_sleep_start();
}


// ---------- MQTT Handlers ----------
static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    esp_mqtt_event_handle_t event = event_data;
    esp_mqtt_client_handle_t client = event->client;

    switch (event->event_id) {
        case MQTT_EVENT_CONNECTED: {
            ESP_LOGI(TAG, "MQTT connected");

            // Discovery payload for HA
            char config_payload[2048];
            snprintf(config_payload, sizeof(config_payload),
             "{"
             "\"dev\": {"
                 "\"ids\": [\"%s\"],"
                 "\"name\": \"%s\","
                 "\"mdl\": \"MDL1\","
                 "\"mf\": \"Yevhen Kochuiev\""
             "},"
             "\"o\": {"
                 "\"name\": \"ESP-IDF\","
                 "\"sw\": \"5.5.1\","
                 "\"url\": \"http://kochuev.com/\""
             "},"
             "\"cmps\": {"
                "\"counter\": {"
                    "\"name\": \"Pulses\","
                    "\"p\": \"sensor\","
                    "\"state_topic\": \"%s\","
                    "\"state_class\": \"total_increasing\","
                    "\"unit_of_measurement \": \"pulses\","
                    "\"unique_id\": \"%s\""
                "},"
                "\"battery\": {"
                    "\"p\": \"sensor\","
                    "\"state_topic\": \"%s\","
                    "\"unit_of_measurement\": \"%%\","
                    "\"device_class\": \"battery\","
                    "\"unique_id\": \"%s\""
                "},"
                "\"battery_voltage\": {"
                    "\"name\": \"Battery Voltage\","
                    "\"p\": \"sensor\","
                    "\"state_topic\": \"%s\","
                    "\"unit_of_measurement\": \"V\","
                    "\"device_class\": \"voltage\","
                    "\"entity_category\": \"diagnostic\","
                    "\"unique_id\": \"%s\""
                "},"
                "\"wifi_rssi\": {"
                    "\"p\": \"sensor\","
                    "\"state_topic\": \"%s\","
                    "\"unit_of_measurement\": \"dBm\","
                    "\"device_class\": \"signal_strength\","
                    "\"entity_category\": \"diagnostic\","
                    "\"unique_id\": \"%s\""
                "},"
                "\"hang_cnt\": {"
                    "\"name\": \"ULP Hanged\","
                    "\"p\": \"sensor\","
                    "\"state_topic\": \"%s\","
                    "\"unit_of_measurement\": \"times\","
                    "\"state_class\": \"total\","
                    "\"entity_category\": \"diagnostic\","
                    "\"unique_id\": \"%s\""
                "}"
             "}"
             "}",
             DEVICE_ID, 
             DEVICE_NAME,
             STATE_TOPIC,
             SENSOR_ID,
             BATTERY_STATE_TOPIC,
             BATTERY_SENSOR_ID,
             BATTERY_VOLTAGE_STATE_TOPIC,
             BATTERY_VOLTAGE_SENSOR_ID,
             RSSI_STATE_TOPIC,
             RSSI_SENSOR_ID,
             HANG_CNT_STATE_TOPIC,
             HANG_CNT_SENSOR_ID
            );  

            // Publish discovery message (retain it so HA keeps it after restart)
            dcs_msg_id = esp_mqtt_client_publish(client, CONFIG_TOPIC, config_payload, 0, 1, 1);
            ESP_LOGI(TAG, "Published HA discovery config to %s", CONFIG_TOPIC);

            // Increment and publish pulse count
            char payload[32];
            snprintf(payload, sizeof(payload), "%ld", ulp_pulse_count);
            st_msg_id = esp_mqtt_client_publish(client, STATE_TOPIC, payload, 0, 1, 1);
            ESP_LOGI(TAG, "Published pulse count: %ld", ulp_pulse_count);

            // Publish battery percent and voltage
            float battery_voltage = read_battery_voltage();
            float battery_percent = lifepo4_voltage_to_percent(battery_voltage);
            snprintf(payload, sizeof(payload), "%.2f", battery_percent);
            battery_msg_id = esp_mqtt_client_publish(client, BATTERY_STATE_TOPIC, payload, 0, 1, 1);
            ESP_LOGI(TAG, "Published battery percent: %.2f", battery_percent);
            snprintf(payload, sizeof(payload), "%.2f", battery_voltage);
            battery_voltage_msg_id = esp_mqtt_client_publish(client, BATTERY_VOLTAGE_STATE_TOPIC, payload, 0, 1, 1);
            ESP_LOGI(TAG, "Published battery voltage: %.2f", battery_voltage);

            // Publish RSSI value
            snprintf(payload, sizeof(payload), "%d", rssi_value);
            rssi_msg_id = esp_mqtt_client_publish(client, RSSI_STATE_TOPIC, payload, 0, 1, 1);
            ESP_LOGI(TAG, "Published RSSI value: %d", rssi_value);

            snprintf(payload, sizeof(payload), "%u", hang_cnt);
            hang_cnt_msg_id = esp_mqtt_client_publish(client, HANG_CNT_STATE_TOPIC, payload, 0, 1, 1);
            ESP_LOGI(TAG, "Published ULP hang count value: %u", hang_cnt);

            break;
        }
        case MQTT_EVENT_PUBLISHED: {
            if (event->msg_id == dcs_msg_id) {
                ESP_LOGI(TAG, "MQTT messages successfully published discovery message (msg_id=%d)", event->msg_id);
                xEventGroupSetBits(mqtt_event_group, MQTT_PUBLISHED_DSC_MSG);
            } else if (event->msg_id == st_msg_id) {
                ESP_LOGI(TAG, "MQTT messages successfully published state message (msg_id=%d)", event->msg_id);
                xEventGroupSetBits(mqtt_event_group, MQTT_PUBLISHED_ST_MSG);
            } else if (event->msg_id == battery_msg_id) {
                ESP_LOGI(TAG, "MQTT messages successfully published battery message (msg_id=%d)", event->msg_id);
                xEventGroupSetBits(mqtt_event_group, MQTT_PUBLISHED_BATTERY_MSG);
            } else if (event->msg_id == battery_voltage_msg_id) {
                ESP_LOGI(TAG, "MQTT messages successfully published battery voltage message (msg_id=%d)", event->msg_id);
                xEventGroupSetBits(mqtt_event_group, MQTT_PUBLISHED_BATTERY_VOLTAGE_MSG);
            } else if (event->msg_id == rssi_msg_id) {
                ESP_LOGI(TAG, "MQTT messages successfully published RSSI message (msg_id=%d)", event->msg_id);
                xEventGroupSetBits(mqtt_event_group, MQTT_PUBLISHED_RSSI_MSG);
            } else if (event->msg_id == hang_cnt_msg_id) {
                ESP_LOGI(TAG, "MQTT messages successfully published hang count message (msg_id=%d)", event->msg_id);
                xEventGroupSetBits(mqtt_event_group, MQTT_PUBLISHED_HANG_CNT_MSG);
            }
            break;
        }
        default:
            break;
    }
}

// ---------- MQTT Start ----------
static esp_mqtt_client_handle_t mqtt_start(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = CONFIG_PROJECT_MQTT_URI,
        .session.protocol_ver = MQTT_PROTOCOL_V_3_1_1,
        .credentials.username = CONFIG_PROJECT_MQTT_USER_NAME,
        .credentials.authentication.password = CONFIG_PROJECT_MQTT_PASSWORD,
    };

    esp_mqtt_client_handle_t client = esp_mqtt_client_init(&mqtt_cfg);
    // Register with the correct handler signature
    esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, mqtt_event_handler, client);
    esp_mqtt_client_start(client);
    return client;
}

// ---------- ULP-RISC-V Program Initialization ----------
static void init_ulp_program(uint32_t pulse_count)
{
    esp_err_t err;
    err = ulp_riscv_load_binary(ulp_main_bin_start, (ulp_main_bin_end - ulp_main_bin_start));
    ESP_LOGI(TAG, "ULP-RISC-V binary loaded: %d", err);

    ulp_pulse_count = pulse_count;
    ESP_LOGI(TAG, "ULP-RISC-V pulse count set: %d", ulp_pulse_count);

    ulp_set_wakeup_period(0, ULP_SLEEP_US);

    /* Start the program */
    err = ulp_riscv_run();
    ESP_LOGI(TAG, "ULP-RISC-V program started: %d", err);
}


// ---------- MAIN ----------
void app_main(void)
{
    esp_err_t err;
    err = nvs_flash_init();
    ESP_LOGI(TAG, "NVS Flash initialized: %d", err);

    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
    ESP_LOGI(TAG, "Wakeup cause: %d", cause);

    err = esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON);
    ESP_LOGI(TAG, "RTC_PERIPH power domain configured: %d", err);
    
    err = esp_sleep_enable_ulp_wakeup();
    ESP_LOGI(TAG, "ULP wakeup enabled: %d", err);

    err = esp_sleep_enable_timer_wakeup((uint64_t)CONFIG_PROJECT_DEEP_SLEEP_INTERVAL_SEC * 1000000ULL);
    ESP_LOGI(TAG, "Timer wakeup enabled: %d", err);

    battery_adc_init();
    ESP_LOGI(TAG, "Battery ADC initialized");

    if (cause == ESP_SLEEP_WAKEUP_ULP || cause == ESP_SLEEP_WAKEUP_TIMER) {
        if (cause == ESP_SLEEP_WAKEUP_TIMER) {
            ESP_LOGI(TAG, "Woke up from timer to publish pulse count.");
        } else {
            ESP_LOGI(TAG, "Woke up from ULP-RISC-V.");
        }

        if (ulp_heartbeat != last_ulp_heartbeat) {
            ESP_LOGI(TAG, "ULP ok, heartbeat changed: %u -> %u", last_ulp_heartbeat, ulp_heartbeat);
            last_ulp_heartbeat = ulp_heartbeat;
        } else {
            hang_cnt++;
            ESP_LOGW(TAG, "ULP hanged, heartbeat: %u", last_ulp_heartbeat);
            // Re-initialize ULP program
            init_ulp_program(ulp_pulse_count);
            ESP_LOGW(TAG, "ULP program re-initialized.");   
        }

        // Store pulse count to NVS
        nvs_handle_t nvs_handle;
        esp_err_t nvs_err = nvs_open("storage", NVS_READWRITE, &nvs_handle);
        if (nvs_err == ESP_OK) {
            nvs_err = nvs_set_u32(nvs_handle, "pulse_count", ulp_pulse_count);
            if (nvs_err == ESP_OK) {
                nvs_err = nvs_commit(nvs_handle);
                ESP_LOGI(TAG, "Stored pulse count to NVS: %ld", ulp_pulse_count);
            } else {
                ESP_LOGE(TAG, "Failed to set pulse count in NVS: %d", nvs_err);
            }
            nvs_close(nvs_handle);
        } else {
            ESP_LOGE(TAG, "Failed to open NVS handle: %d", nvs_err);
        }
    } else {
            /* not a wakeup from ULP, load the firmware */
            ESP_LOGI(TAG, "Not a ULP-RISC-V wakeup, initializing ULP program! \n");

            nvs_handle_t nvs_handle;
            uint32_t nvs_pulse_count = 0;
            esp_err_t nvs_err = nvs_open("storage", NVS_READWRITE, &nvs_handle);
            if (nvs_err == ESP_OK) {
                nvs_err = nvs_get_u32(nvs_handle, "pulse_count", &nvs_pulse_count);
                if (nvs_err == ESP_OK) {
                    ESP_LOGI(TAG, "Read pulse count from NVS: %d", nvs_pulse_count);
                } else {
                    ESP_LOGW(TAG, "No pulse count in NVS, initializing to 0");
                }
                nvs_close(nvs_handle);
            } else {
                ESP_LOGE(TAG, "Failed to open NVS handle: %d", nvs_err);
            }

            init_ulp_program(nvs_pulse_count);
    }

    mqtt_event_group = xEventGroupCreate();

    wifi_connect();
    esp_mqtt_client_handle_t client = mqtt_start();

    // Wait for publish to finish or timeout
    ESP_LOGI(TAG, "Waiting for MQTT publish confirmation...");
    EventBits_t bits = xEventGroupWaitBits(
        mqtt_event_group,
        MQTT_PUBLISHED_DSC_MSG |
        MQTT_PUBLISHED_ST_MSG |
        MQTT_PUBLISHED_BATTERY_MSG |
        MQTT_PUBLISHED_BATTERY_VOLTAGE_MSG |
        MQTT_PUBLISHED_RSSI_MSG |
        MQTT_PUBLISHED_HANG_CNT_MSG,
        pdTRUE,    // clear bits after waiting
        pdTRUE,    // wait for all bits
        pdMS_TO_TICKS(5000)  // timeout
    );

    if (bits & (MQTT_PUBLISHED_DSC_MSG | MQTT_PUBLISHED_ST_MSG | MQTT_PUBLISHED_BATTERY_MSG | MQTT_PUBLISHED_BATTERY_VOLTAGE_MSG | MQTT_PUBLISHED_RSSI_MSG | MQTT_PUBLISHED_HANG_CNT_MSG)) {
        ESP_LOGI(TAG, "All MQTT messages published successfully.");
    } else {
        ESP_LOGW(TAG, "Timeout waiting for MQTT publish confirmation.");
    }

    esp_mqtt_client_stop(client);
    esp_mqtt_client_destroy(client);
    esp_wifi_stop();

    vTaskDelay(pdMS_TO_TICKS(100));

    ESP_LOGI(TAG, "Entering deep sleep now.");
    esp_deep_sleep_start();
    }
