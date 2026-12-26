#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// Drive the production reporting path with scripted station and broker events.
typedef int esp_err_t, esp_event_base_t, EventBits_t, EventGroupHandle_t, TickType_t;
enum { ESP_OK, ESP_FAIL, ESP_ERR_TIMEOUT, ESP_ERR_NO_MEM, ESP_ERR_WIFI_NOT_CONNECT,
       ESP_ERR_WIFI_STOP_STATE, ESP_ERR_WIFI_NOT_STARTED };
enum { WIFI_EVENT, IP_EVENT, WIFI_EVENT_STA_START, WIFI_EVENT_STA_STOP, WIFI_EVENT_STA_DISCONNECTED,
       IP_EVENT_STA_GOT_IP, ESP_EVENT_ANY_ID, WIFI_AUTH_WPA2_PSK };
enum { BIT0 = 1, BIT1 = 2, BIT2 = 4, BIT3 = 8, BIT4 = 16, BIT5 = 32, BIT6 = 64 };
static int flags, attempts, configs, starts, stops, mqtt_starts;
static int64_t elapsed_ms;
static bool ap_locked;
static const char *scenario;
static void (*shutdown_hook)(void);
static void (*application_hook)(void);
static jmp_buf parked;
static bool shutdown_returned;

static void request_restart(void)
{
    int before = flags;
    if (shutdown_hook) {
        shutdown_hook();
    }
    application_hook();
    assert(flags == before);
    shutdown_returned = true;
}

static void suspend_reporter(void)
{
    assert(shutdown_returned);
    longjmp(parked, 1);
}

static int stop_wifi(void)
{
    stops++;
    if (!strcmp(scenario, "restart_cleanup")) {
        request_restart();
    }
    return ESP_OK;
}

static int register_hook(void (*hook)(void))
{
    if (!application_hook) {
        application_hook = hook;
    } else if (!strcmp(scenario, "hook_failure")) {
        return ESP_ERR_NO_MEM;
    } else {
        shutdown_hook = hook;
    }
    return ESP_OK;
}

static int start_wifi_driver(void)
{
    assert(configs == 1 && application_hook && shutdown_hook);
    starts++;
    if (!strcmp(scenario, "restart_startup")) {
        request_restart();
    }
    return ESP_OK;
}

static int wait_for(int mask, int timeout);
static int clear_bits(int mask)
{
    int previous = flags;
    flags &= ~mask;
    return previous;
}
#define RTC_DATA_ATTR
#define ESP_LOGW(...) ((void)0)
#define ESP_LOGE(...) ((void)0)
#define ESP_RETURN_ON_ERROR(call, ...) do { int rc = (call); if (rc) return rc; } while (0)
#define ESP_ERROR_CHECK_WITHOUT_ABORT(call) assert((call) == ESP_OK)
#define ESP_ERROR_CHECK(call) assert((call) == ESP_OK)
#define esp_timer_get_time() (elapsed_ms * 1000)
#define pdMS_TO_TICKS(ms) (ms)
#define vTaskSuspend(task) suspend_reporter()
#define xEventGroupCreate() 1
#define xEventGroupSetBits(g,b) (flags |= (b))
#define xEventGroupGetBits(g) flags
#define xEventGroupClearBits(g,b) clear_bits(b)
#define xEventGroupWaitBits(g,b,c,a,t) wait_for(b,t)
#define esp_register_shutdown_handler(cb) register_hook(cb)
#define esp_unregister_shutdown_handler(cb) (assert(shutdown_hook == (cb)), shutdown_hook = NULL, ESP_OK)
#define esp_netif_init() ESP_OK
#define esp_event_loop_create_default() ESP_OK
#define esp_netif_create_default_wifi_sta() 1
#define esp_event_handler_register(base,id,cb,arg) ESP_OK
#define CONFIG_PROJECT_WIFI_SSID "test"
#define CONFIG_PROJECT_WIFI_PASS "test"
typedef int wifi_init_config_t;
enum { WIFI_FAST_SCAN, WIFI_ALL_CHANNEL_SCAN, WIFI_CONNECT_AP_BY_SIGNAL };
typedef struct { int reason; } wifi_event_sta_disconnected_t;
typedef struct { int primary, rssi; uint8_t bssid[6]; } wifi_ap_record_t;
typedef struct {
    struct {
        char ssid[32], password[64];
        struct { int authmode; } threshold;
        int channel, bssid_set, scan_method, sort_method;
        uint8_t bssid[6];
    } sta;
} wifi_config_t;
#define WIFI_INIT_CONFIG_DEFAULT() 0
#define esp_wifi_init(c) ((void)(c), ESP_OK)
#define esp_wifi_set_storage(s) ESP_OK
#define esp_wifi_set_mode(m) ESP_OK
#define esp_wifi_set_config(i,c) set_config(c)
static int set_config(const wifi_config_t *config)
{
    ap_locked = config->sta.bssid_set;
    assert(config->sta.channel == (ap_locked ? 6 : 0));
    assert(config->sta.scan_method == (ap_locked ? WIFI_FAST_SCAN : WIFI_ALL_CHANNEL_SCAN));
    assert(config->sta.sort_method == WIFI_CONNECT_AP_BY_SIGNAL);
    configs++;
    return ESP_OK;
}
#define esp_wifi_start() start_wifi_driver()
#define esp_wifi_connect() (assert((flags & STA_STARTED) && !(flags & STA_STOPPED)), attempts++, ESP_OK)
#define esp_wifi_disconnect() ESP_OK
#define esp_wifi_sta_get_ap_info(ap) (*(ap) = (wifi_ap_record_t){.primary = 6}, ESP_OK)
#define esp_wifi_stop() stop_wifi()

enum { MQTT_EVENT_CONNECTED, MQTT_EVENT_PUBLISHED, MQTT_EVENT_ERROR, MQTT_EVENT_DISCONNECTED,
       MQTT_ERROR_TYPE_CONNECTION_REFUSED, MQTT_ERROR_TYPE_TCP_TRANSPORT, MQTT_PROTOCOL_V_3_1_1 };
typedef struct { int error_type; } esp_mqtt_error_codes_t;
typedef int esp_mqtt_client_handle_t;
typedef struct { int client, msg_id; esp_mqtt_error_codes_t *error_handle; } *esp_mqtt_event_handle_t;
typedef struct {
    struct { struct { const char *uri; } address; } broker;
    struct { int protocol_ver; } session;
    struct { const char *username; struct { const char *password; } authentication; } credentials;
    struct { int disable_auto_reconnect, timeout_ms; } network;
} esp_mqtt_client_config_t;
#define CONFIG_PROJECT_MQTT_URI "test"
#define CONFIG_PROJECT_MQTT_USER_NAME "test"
#define CONFIG_PROJECT_MQTT_PASSWORD "test"
#define esp_mqtt_client_init(c) ((void)(c), 1)
#define esp_mqtt_client_register_event(c,id,cb,arg) ((void)(cb), ESP_OK)
#define esp_mqtt_client_start(c) (assert(flags & GOT_IP), mqtt_starts++, ESP_OK)
static int publish(const char *topic, const char *value)
{
    if (strstr(topic, "/config") || strstr(topic, "_diagnostics/")) {
        puts(value);
    }
    return 1;
}
#define esp_mqtt_client_publish(c,topic,value,...) publish(topic,value)
#define esp_mqtt_client_stop(c) ((void)0)
#define esp_mqtt_client_destroy(c) ((void)0)
static const struct { char version[32]; } app_desc = {"test-version"};
#define esp_app_get_description() (&app_desc)
#include "../main/telemetry.c"

esp_err_t read_battery_voltage(float *v) { return ESP_OK; }
float lifepo4_voltage_to_percent(float v) { return 0; }

static int wait_for(int mask, int timeout)
{
    assert((mask & STA_STOPPED) && timeout > 0 && timeout <= 10000);
    if (mask == STA_STOPPED) {
        assert(timeout <= 500);
        elapsed_ms += timeout;
    } else if (mask & STA_STARTED) {
        assert(!attempts);
        elapsed_ms += 100;
        if (strcmp(scenario, "timeout")) {
            wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_STA_START, NULL);
        }
    } else if (mask & GOT_IP) {
        assert(ap_locked == (attempts == 1 && (!strcmp(scenario, "cached") || !strcmp(scenario, "stale"))));
        assert(timeout <= (ap_locked ? 3000 : 7000));
        if (!strcmp(scenario, "outage") || (!strcmp(scenario, "stale") && attempts < 6)) {
            elapsed_ms += timeout;
            assert(elapsed_ms <= 60000);
            return 0;
        }
        if (!strcmp(scenario, "restart")) {
            request_restart();
            wifi_event_sta_disconnected_t event = {.reason = 8};
            wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, &event);
        } else if (!strcmp(scenario, "stop")) {
            wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_STA_STOP, NULL);
        } else if (attempts < 3) {
            wifi_event_sta_disconnected_t event = {.reason = 8};
            wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, &event);
        } else {
            wifi_event(NULL, IP_EVENT, IP_EVENT_STA_GOT_IP, NULL);
        }
    } else if (mask == (DISCONNECTED | STA_STOPPED)) {
        flags |= DISCONNECTED;
    } else if (!strcmp(scenario, "restart_mqtt")) {
        request_restart();
        flags |= SENT;
    } else if (!strcmp(scenario, "mqtt_stop")) {
        wifi_event(NULL, WIFI_EVENT, WIFI_EVENT_STA_STOP, NULL);
    } else {
        flags |= SENT;
    }
    return flags & mask;
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    scenario = argv[1];
    if (!strcmp(scenario, "diagnostics")) {
        send_discovery = true;
        report_t report = {
            .diagnostics = {.regressions = 1, .invalid_states = 2, .awake_watchdogs = 3},
            .last_recovery = "COUNTER_REGRESSION", .recovery = "RECOVERED",
            .wake = "TIMER", .reset = "DEEPSLEEP", .checkpointed = true,
        };
        assert(queue_report(1, &report));
        return 0;
    }
    bool cached = !strcmp(scenario, "cached") || !strcmp(scenario, "stale");
    channel = cached ? 6 : 0;
    init_restart_guard();
    if (setjmp(parked)) {
        if (!strcmp(scenario, "restart_startup")) {
            assert(!attempts && !mqtt_starts && !stops);
        } else if (!strcmp(scenario, "restart_after")) {
            assert(!shutdown_hook && stops == 1);
        } else if (!strcmp(scenario, "restart")) {
            assert(attempts == 1 && !mqtt_starts && !stops && !wifi_reason);
        } else {
            assert(mqtt_starts == 1 && stops == !strcmp(scenario, "restart_cleanup"));
        }
        return 0;
    }
    report_result_t result = publish_report(&(report_t){0});
    if (!strcmp(scenario, "restart_after")) {
        request_restart();
        yield_to_restart();
    }
    assert(strncmp(scenario, "restart", 7) != 0);
    assert(!shutdown_hook);
    if (!strcmp(scenario, "hook_failure")) {
        assert(result == REPORT_WIFI_FAILED && !starts && !attempts);
    } else if (!strcmp(scenario, "outage")) {
        assert(result == REPORT_WIFI_FAILED && !mqtt_starts && stops == 1);
        assert(elapsed_ms == 60000 && attempts == 8);
    } else if (!strcmp(scenario, "stale")) {
        assert(result == REPORT_OK && attempts == 6 && configs == 2 && mqtt_starts == 1);
        assert(wifi_ms == 33100 && channel == 6);
    } else if (!strcmp(scenario, "timeout")) {
        assert(result == REPORT_WIFI_FAILED && !attempts && !mqtt_starts && stops == 1);
    } else if (!strcmp(scenario, "stop")) {
        assert(result == REPORT_WIFI_FAILED && attempts == 1 && !mqtt_starts && !stops);
    } else if (!strcmp(scenario, "mqtt_stop")) {
        assert(result == REPORT_WIFI_FAILED && mqtt_starts == 1 && !stops);
    } else {
        assert(result == REPORT_OK && attempts == 3 && mqtt_starts == 1 && stops == 1);
        assert(configs == (cached ? 2 : 1) && wifi_reason == 8);
    }
}
