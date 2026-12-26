#include <time.h>
#include "driver/rtc_io.h"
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
#define BUTTON_GPIO GPIO_NUM_0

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
static RTC_DATA_ATTR time_t boot_time;
static RTC_DATA_ATTR time_t ulp_start_time;
static RTC_DATA_ATTR uint32_t wakeups;
static RTC_DATA_ATTR uint64_t total_active_us;
static RTC_DATA_ATTR bool waiting_for_release;
static RTC_DATA_ATTR time_t timer_deadline;
static RTC_DATA_ATTR time_t retry_after;
static RTC_DATA_ATTR uint32_t wifi_failures;
static RTC_DATA_ATTR uint32_t mqtt_failures;
static RTC_DATA_ATTR uint32_t consecutive_failures;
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

static void try_report(report_t *report)
{
    if (!report->manual && time(NULL) < retry_after) {
        return;
    }
    report->diagnostics = diagnostics;
    report->wifi_failures = wifi_failures;
    report->mqtt_failures = mqtt_failures;
    report->consecutive_failures = consecutive_failures;
    report_result_t result = publish_report(report);
    if (result == REPORT_OK) {
        consecutive_failures = 0;
        retry_after = 0;
        return;
    }
    if (result == REPORT_WIFI_FAILED) {
        wifi_failures++;
    } else {
        mqtt_failures++;
    }
    if (consecutive_failures < UINT32_MAX) {
        consecutive_failures++;
    }
    unsigned delay_s = consecutive_failures >= 6 ? 1800 : 60U << (consecutive_failures - 1);
    retry_after = time(NULL) + delay_s;
    ESP_LOGW(TAG, "Report retry in %u s", delay_s);
}

static void finish_cycle(bool release_only)
{
    ESP_ERROR_CHECK(rtc_gpio_init(BUTTON_GPIO));
    ESP_ERROR_CHECK(rtc_gpio_set_direction(BUTTON_GPIO, RTC_GPIO_MODE_INPUT_ONLY));
    ESP_ERROR_CHECK(rtc_gpio_pulldown_dis(BUTTON_GPIO));
    ESP_ERROR_CHECK(rtc_gpio_pullup_en(BUTTON_GPIO));
    // EXT1 is level-triggered. A held button must wake on release, not repeatedly on LOW.
    waiting_for_release = rtc_gpio_get_level(BUTTON_GPIO) == 0;
    ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(1ULL << BUTTON_GPIO,
        waiting_for_release ? ESP_EXT1_WAKEUP_ANY_HIGH : ESP_EXT1_WAKEUP_ANY_LOW));
    time_t now = time(NULL);
    if (!release_only) {
        timer_deadline = now + CONFIG_PROJECT_DEEP_SLEEP_INTERVAL_SEC;
        // Keep regular checkpoints during long outages, without postponing the retry.
        if (retry_after > now && retry_after < timer_deadline) {
            timer_deadline = retry_after;
        }
    }
    time_t remaining = timer_deadline > now ? timer_deadline - now : 1;
    ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(remaining * 1000000ULL));
    uint64_t active_us = esp_timer_get_time();
    diagnostics.active_ms = active_us / 1000;
    total_active_us += active_us;
    esp_deep_sleep_start();
}

void app_main(void)
{
    uint32_t causes = esp_sleep_get_wakeup_causes();
    esp_reset_reason_t reset = esp_reset_reason();
    time_t now = time(NULL);
    if (reset == ESP_RST_DEEPSLEEP) {
        wakeups++;
    } else {
        boot_time = now;
        wakeups = 0;
        total_active_us = 0;
    }
    bool trap = causes & (1U << ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG);
    bool timer = causes & (1U << ESP_SLEEP_WAKEUP_TIMER);
    bool pulse = causes & (1U << ESP_SLEEP_WAKEUP_ULP);
    bool ext1 = causes & (1U << ESP_SLEEP_WAKEUP_EXT1);
    bool manual = ext1 && !waiting_for_release;
    if (ext1 && waiting_for_release && now >= timer_deadline) {
        timer = true;
    }
    ESP_ERROR_CHECK(esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_AUTO));
    if (ext1 && waiting_for_release && !trap && !timer && !pulse) {
        if (initialized && !suspended) {
            ESP_ERROR_CHECK(esp_sleep_enable_ulp_wakeup());
        }
        finish_cycle(true);
        return;
    }
    if (reset != ESP_RST_DEEPSLEEP && !(reset == ESP_RST_SW && restart_guard == RESTART_PENDING)) {
        restart_guard = 0;
        diagnostics = (diagnostics_t){0};
    }
    report_t report = {
        .wake = trap ? "TRAP" : manual ? "BUTTON" : timer ? "TIMER" : pulse ? "ULP" : "BOOT",
        .manual = manual,
        .reset = reset_name(reset),
        .recovery = "NOT_NEEDED",
        .gpio = LEVEL_UNKNOWN,
        .uptime_s = now >= boot_time ? now - boot_time : 0,
        .wakeups = wakeups,
        .total_active_s = total_active_us / 1000000,
    };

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
                report.recovery = "STORAGE_ERROR";
                try_report(&report);
            }
            finish_cycle(false);
            return;
        }
        initialized = true;
        suspended = true;
    }

    const volatile uint32_t *heartbeat = &ulp_heartbeat;
    consecutive_traps = trap ? consecutive_traps + 1 : 0;
    if (manual && !suspended && !trap && *heartbeat == last_heartbeat) {
        // A press can follow sleep entry before the next ULP sample.
        vTaskDelay(pdMS_TO_TICKS(150));
    }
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
        if (!suspended) {
            ulp_start_time = time(NULL);
        }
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
        report.ulp_uptime_s = now >= ulp_start_time ? now - ulp_start_time : 0;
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
    try_report(&report);

    if (suspended && consecutive_traps < 3 && report.checkpointed && restart_guard != RESTART_PENDING) {
        restart_guard = RESTART_PENDING;
        esp_restart();
    }
    finish_cycle(false);
}
