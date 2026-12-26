#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "ulp_riscv.h"
#include "ulp_main.h"
#include "ulp/timing.h"
#include "telemetry.h"

extern const uint8_t ulp_main_bin_start[] asm("_binary_ulp_main_bin_start");
extern const uint8_t ulp_main_bin_end[] asm("_binary_ulp_main_bin_end");

#define TAG "GAS_METER"
#define RESTART_PENDING 0x554c5052U

typedef struct {
    uint32_t count;
    uint32_t level;
} reading_t;

static RTC_NOINIT_ATTR diagnostics_t diagnostics;
static RTC_DATA_ATTR uint32_t last_heartbeat;
static RTC_DATA_ATTR bool initialized;
static RTC_DATA_ATTR bool suspended;
static RTC_DATA_ATTR uint32_t consecutive_traps;
static RTC_DATA_ATTR reading_t saved;
// Unlike RTC_DATA_ATTR, this guard must survive esp_restart().
static RTC_NOINIT_ATTR uint32_t restart_guard;

static esp_err_t restore(nvs_handle_t nvs, reading_t *reading)
{
    uint64_t packed;
    esp_err_t err = nvs_get_u64(nvs, "reading", &packed);
    if (err == ESP_OK) {
        if ((packed >> 32) > LEVEL_UNKNOWN) {
            return ESP_ERR_INVALID_STATE;
        }
        reading->level = packed >> 32;
        reading->count = (uint32_t)packed;
        return ESP_OK;
    }
    if (err != ESP_ERR_NVS_NOT_FOUND) {
        return err;
    }

    // Older firmware only stored the count. Establish a baseline without an edge.
    reading->level = LEVEL_UNKNOWN;
    err = nvs_get_u32(nvs, "pulse_count", &reading->count);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        reading->count = 0;
        return ESP_OK;
    }
    return err;
}

static esp_err_t checkpoint(nvs_handle_t nvs, reading_t reading)
{
    static RTC_DATA_ATTR bool commit_pending;
    uint64_t packed = ((uint64_t)reading.level << 32) | reading.count;
    uint64_t previous;
    esp_err_t err = nvs_get_u64(nvs, "reading", &previous);
    if (err == ESP_OK) {
        if (previous == packed && !commit_pending) {
            return ESP_OK;
        }
        if ((uint32_t)previous > reading.count || (previous >> 32) > LEVEL_UNKNOWN) {
            return ESP_ERR_INVALID_STATE;
        }
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        return err;
    }
    err = nvs_set_u64(nvs, "reading", packed);
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
        commit_pending = err != ESP_OK;
    }
    return err;
}

static reading_t snapshot(void)
{
    const volatile uint32_t *level = &ulp_stable_level;
    const volatile uint32_t *counts = ulp_counts;
    reading_t reading;
    do {
        reading.level = *level;
        if (reading.level > LEVEL_UNKNOWN) {
            ESP_LOGE(TAG, "Invalid ULP level; retaining last checkpoint");
            return saved;
        }
        reading.count = counts[reading.level];
    } while (*level != reading.level);
    return reading;
}

static void stop_ulp(void)
{
    ulp_riscv_timer_stop();
    ulp_riscv_reset();
    esp_rom_delay_us(20);
}

static esp_err_t start_ulp(reading_t reading)
{
    esp_err_t err = ulp_riscv_load_binary(ulp_main_bin_start, ulp_main_bin_end - ulp_main_bin_start);
    if (err != ESP_OK) {
        return err;
    }
    ulp_counts[reading.level] = reading.count;
    ulp_stable_level = reading.level;
    err = ulp_set_wakeup_period(0, ULP_SLEEP_US);
    return err == ESP_OK ? ulp_riscv_run() : err;
}

static bool recover(bool running)
{
    const volatile uint32_t *heartbeat = &ulp_heartbeat;
    stop_ulp();
    if (running) {
        saved = snapshot();
    }
    // Repeated trap wakes can drain the battery even if each short probe passes.
    if (consecutive_traps >= 3) {
        ESP_LOGE(TAG, "Repeated ULP traps; suspending until timer wake");
        diagnostics.failures++;
        return false;
    }
    for (int attempt = 1; attempt <= 3; ++attempt) {
        esp_err_t err = start_ulp(saved);
        if (err == ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(150));
            if (*heartbeat >= 2) {
                ESP_LOGI(TAG, "ULP running on attempt %d", attempt);
                return true;
            }
            stop_ulp();
            saved = snapshot();
            err = ESP_ERR_TIMEOUT;
        } else {
            stop_ulp();
        }
        ESP_LOGE(TAG, "ULP attempt %d failed: %s", attempt, esp_err_to_name(err));
    }
    diagnostics.failures++;
    return false;
}

static const char *reset_name(esp_reset_reason_t reason)
{
    switch (reason) {
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_SW: return "SOFTWARE";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_TASK_WDT:
    case ESP_RST_INT_WDT:
    case ESP_RST_WDT: return "WATCHDOG";
    default: return "OTHER";
    }
}

void app_main(void)
{
    uint32_t causes = esp_sleep_get_wakeup_causes();
    esp_reset_reason_t reset = esp_reset_reason();
    bool trap = causes & (1U << ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG);
    bool timer = causes & (1U << ESP_SLEEP_WAKEUP_TIMER);
    bool pulse = causes & (1U << ESP_SLEEP_WAKEUP_ULP);
    if (reset != ESP_RST_DEEPSLEEP && !(reset == ESP_RST_SW && restart_guard == RESTART_PENDING)) {
        restart_guard = 0;
        diagnostics = (diagnostics_t){0};
    }
    report_t report = {
        .wake = trap ? "TRAP" : timer ? "TIMER" : pulse ? "ULP" : "BOOT",
        .reset = reset_name(reset),
        .recovery = "NOT_NEEDED",
        .gpio = LEVEL_UNKNOWN,
    };
    ESP_ERROR_CHECK(esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_AUTO));
    ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(CONFIG_PROJECT_DEEP_SLEEP_INTERVAL_SEC * 1000000ULL));

    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_flash_init();
    if (err == ESP_OK) {
        err = nvs_open("storage", NVS_READWRITE, &nvs);
    }
    if (!initialized) {
        if (err == ESP_OK) {
            err = restore(nvs, &saved);
        }
        if (err != ESP_OK) {
            diagnostics.nvs_errors++;
            ESP_LOGE(TAG, "Cannot restore reading: %s; retrying after sleep", esp_err_to_name(err));
            if (nvs) {
                nvs_close(nvs);
                report.diagnostics = diagnostics;
                report.recovery = "STORAGE_ERROR";
                publish_report(&report);
            }
            esp_deep_sleep_start();
        }
        initialized = true;
        suspended = true;
    }

    const volatile uint32_t *heartbeat = &ulp_heartbeat;
    consecutive_traps = trap ? consecutive_traps + 1 : 0;
    bool stalled = !suspended && !trap && *heartbeat == last_heartbeat;
    if (trap || stalled) {
        if (trap) {
            diagnostics.traps++;
        } else {
            diagnostics.hangs++;
        }
        ESP_LOGW(TAG, "ULP %s", trap ? "trap" : "heartbeat stalled");
    }
    if (suspended || trap || stalled) {
        suspended = !recover(!suspended);
        report.recovery = suspended ? "FAILED" : "RECOVERED";
        if (!suspended && !trap && !stalled && !timer) {
            report.recovery = "STARTED";
        }
    } else {
        restart_guard = 0;
    }
    if (!suspended) {
        ESP_ERROR_CHECK(esp_sleep_enable_ulp_wakeup());
        saved = snapshot();
        last_heartbeat = *heartbeat;
        report.heartbeat = last_heartbeat;
        report.gpio = ulp_raw_level;
    }

    if (err == ESP_OK) {
        err = checkpoint(nvs, saved);
    }
    if (nvs) {
        nvs_close(nvs);
    }
    if (err != ESP_OK) {
        diagnostics.nvs_errors++;
        ESP_LOGE(TAG, "Checkpoint failed: %s", esp_err_to_name(err));
    }
    report.checkpointed = err == ESP_OK;
    report.count = saved.count;
    report.diagnostics = diagnostics;
    publish_report(&report);

    if (suspended && consecutive_traps < 3 && report.checkpointed && restart_guard != RESTART_PENDING) {
        restart_guard = RESTART_PENDING;
        esp_restart();
    }
    diagnostics.active_ms = esp_timer_get_time() / 1000;
    esp_deep_sleep_start();
}
