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
#include "rtc_wdt.h"
#include "soc/reset_reasons.h"
#include "ulp_riscv.h"
#include "ulp_main.h"
#include "ulp/timing.h"
#include "telemetry.h"

extern const uint8_t ulp_main_bin_start[] asm("_binary_ulp_main_bin_start");
extern const uint8_t ulp_main_bin_end[] asm("_binary_ulp_main_bin_end");

#define TAG "GAS_METER"
#define RESTART_PENDING 0x554c5052U
#define BUTTON_GPIO GPIO_NUM_0
#define SESSION_MAGIC 0x4D545231U
#define AWAKE_LIMIT_MS 30000U

typedef struct {
    uint32_t count;
    uint32_t level;
} reading_t;

typedef enum { HEALTHY, TRAP, STALL, REGRESSION, INVALID_STATE } fault_t;
static const char *const reasons[] = {"NONE", "TRAP", "HEARTBEAT", "COUNTER_REGRESSION", "INVALID_STATE"};
static RTC_NOINIT_ATTR fault_t last_fault;
static RTC_NOINIT_ATTR uint32_t session_magic;
static RTC_NOINIT_ATTR volatile uint32_t live_marker;
static RTC_NOINIT_ATTR volatile reading_t recovery_reading;
static RTC_NOINIT_ATTR volatile uint32_t recovery_check;
static RTC_NOINIT_ATTR time_t watchdog_until;
static RTC_NOINIT_ATTR uint32_t watchdog_marker;
static RTC_NOINIT_ATTR diagnostics_t diagnostics;
static RTC_DATA_ATTR bool initialized;
static RTC_DATA_ATTR bool suspended;
static RTC_DATA_ATTR uint32_t consecutive_traps;
static RTC_DATA_ATTR reading_t saved;
static RTC_DATA_ATTR uint32_t saved_check;
static RTC_DATA_ATTR time_t boot_time;
static RTC_DATA_ATTR time_t ulp_start_time;
static RTC_DATA_ATTR uint32_t wakeups;
static RTC_DATA_ATTR uint64_t total_active_us;
static RTC_DATA_ATTR bool waiting_for_release;
static RTC_DATA_ATTR time_t timer_deadline;
static RTC_DATA_ATTR time_t retry_after;
static RTC_DATA_ATTR time_t integrity_report_after;
static RTC_DATA_ATTR uint32_t wifi_failures;
static RTC_DATA_ATTR uint32_t mqtt_failures;
static RTC_DATA_ATTR uint32_t consecutive_failures;
// Unlike RTC_DATA_ATTR, this guard must survive esp_restart().
static RTC_NOINIT_ATTR uint32_t restart_guard;

static void arm_awake_watchdog(void)
{
    // A blocked MQTT teardown must not depend on the scheduler to time out.
    rtc_wdt_protect_off();
    rtc_wdt_disable();
    ESP_ERROR_CHECK(rtc_wdt_set_stage(RTC_WDT_STAGE0, RTC_WDT_STAGE_ACTION_RESET_SYSTEM));
    ESP_ERROR_CHECK(rtc_wdt_set_time(RTC_WDT_STAGE0, AWAKE_LIMIT_MS));
    rtc_wdt_enable();
    rtc_wdt_protect_on();
    watchdog_marker = SESSION_MAGIC;
}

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

static esp_err_t store_reading(nvs_handle_t nvs, reading_t reading)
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

static esp_err_t checkpoint(nvs_handle_t nvs, reading_t reading)
{
    esp_err_t err = store_reading(nvs, reading);
    if (err == ESP_OK) {
        recovery_reading.level = UINT32_MAX;
    }
    return err;
}

static fault_t snapshot(reading_t *reading)
{
    const volatile uint32_t *level = &ulp_stable_level;
    const volatile uint32_t *counts = ulp_counts;
    const volatile uint32_t *slot_checks = ulp_checks;
    const volatile uint32_t *raw = &ulp_raw_level;
    const volatile uint32_t *fault = &ulp_state_fault;
    for (int attempt = 0; attempt < 3; ++attempt) {
        uint32_t selector = *level;
        uint32_t current = decode_slot(selector);
        bool corrected = current > LEVEL_UNKNOWN;
        if (corrected) {
            // Only the CPU salvages a one-bit error. Still restart the faulty ULP.
            if (__builtin_popcount(selector ^ SLOT_LOW) == 1) {
                current = 0;
            } else if (__builtin_popcount(selector ^ SLOT_HIGH) == 1) {
                current = 1;
            } else {
                return INVALID_STATE;
            }
        }
        uint32_t count = counts[current];
        uint32_t second = counts[current + SLOT_COUNT];
        uint32_t third = counts[current + 2 * SLOT_COUNT];
        uint32_t check = slot_checks[current];
        if (*level != selector) {
            continue;
        }
        if (count != second || count != third) {
            corrected = true;
            if (second == third) {
                count = second;
            } else if (count != second && count != third) {
                return INVALID_STATE;
            }
        }
        if (current == LEVEL_UNKNOWN) {
            return INVALID_STATE;
        }
        uint32_t check_error = check ^ count_check(count, current);
        if (check_error) {
            // Require an intact selector and unanimous counts before repairing the check.
            if (corrected || __builtin_popcount(check_error) != 1) {
                return INVALID_STATE;
            }
            corrected = true;
        }
        if (count < reading->count) {
            return REGRESSION;
        }
        // A bad raw sample requires recovery, but does not invalidate a sealed edge.
        *reading = (reading_t){count, current};
        return corrected || *fault || *raw > 1 ? INVALID_STATE : HEALTHY;
    }
    return INVALID_STATE;
}

static fault_t probe_ulp(reading_t *reading)
{
    const volatile uint32_t *heartbeat = &ulp_heartbeat;
    uint32_t before = *heartbeat;
    vTaskDelay(pdMS_TO_TICKS(80));
    fault_t fault = snapshot(reading);
    return fault == HEALTHY && *heartbeat == before ? STALL : fault;
}

static void record_fault(fault_t fault)
{
    last_fault = fault;
    if (fault == TRAP) {
        diagnostics.traps++;
    } else if (fault == STALL) {
        diagnostics.hangs++;
    } else if (fault == REGRESSION) {
        diagnostics.regressions++;
    } else if (fault == INVALID_STATE) {
        diagnostics.invalid_states++;
    }
    ESP_LOGW(TAG, "ULP recovery: %s", reasons[fault]);
}

static void stop_ulp(void)
{
    ulp_riscv_timer_stop();
    ulp_riscv_reset();
    esp_rom_delay_us(20);
}

static esp_err_t start_ulp(reading_t reading)
{
    if (reading.level > LEVEL_UNKNOWN) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = ulp_riscv_load_binary(ulp_main_bin_start, ulp_main_bin_end - ulp_main_bin_start);
    if (err != ESP_OK) {
        return err;
    }
    write_count(ulp_counts, reading.level, reading.count);
    ulp_checks[reading.level] = count_check(reading.count, reading.level);
    ulp_stable_level = encode_slot(reading.level);
    err = ulp_set_wakeup_period(0, ULP_SLEEP_US);
    return err == ESP_OK ? ulp_riscv_run() : err;
}

static void retain_recovery_reading(void)
{
    // Publish outside the ULP load region before invalidating the live slot.
    recovery_reading = saved;
    recovery_check = count_check(saved.count, saved.level);
    live_marker = 0;
}

static bool recover(bool running)
{
    const volatile uint32_t *heartbeat = &ulp_heartbeat;
    stop_ulp();
    if (running) {
        snapshot(&saved);
    }
    retain_recovery_reading();
    // Repeated trap wakes can drain the battery even if each short probe passes.
    if (consecutive_traps >= 3) {
        ESP_LOGE(TAG, "Repeated ULP traps; suspending until timer wake");
        diagnostics.failures++;
        return false;
    }
    for (int attempt = 1; attempt <= 3; ++attempt) {
        esp_err_t err = start_ulp(saved);
        if (err == ESP_OK) {
            // Sealed edges are recoverable even while startup is being verified.
            live_marker = SESSION_MAGIC;
            vTaskDelay(pdMS_TO_TICKS(80));
            uint32_t first = *heartbeat;
            vTaskDelay(pdMS_TO_TICKS(80));
            fault_t fault = snapshot(&saved);
            if (first >= 2 && *heartbeat > first && fault == HEALTHY) {
                ulp_start_time = time(NULL);
                ESP_LOGI(TAG, "ULP running on attempt %d", attempt);
                return true;
            }
            stop_ulp();
            snapshot(&saved);
            retain_recovery_reading();
            err = ESP_ERR_TIMEOUT;
            if (fault != HEALTHY && *heartbeat > first) {
                record_fault(fault);
                err = ESP_ERR_INVALID_STATE;
            }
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

static void try_report(report_t *report, bool integrity_fault)
{
    if (!report->manual && time(NULL) < retry_after) {
        return;
    }
    report->diagnostics = diagnostics;
    report->last_recovery = reasons[last_fault];
    report->wifi_failures = wifi_failures;
    report->mqtt_failures = mqtt_failures;
    report->consecutive_failures = consecutive_failures;
    report_result_t result = publish_report(report);
    yield_to_restart();
    if (result == REPORT_OK) {
        if (integrity_fault) {
            integrity_report_after = time(NULL) + 60;
        }
        consecutive_failures = 0;
        retry_after = 0;
        watchdog_until = 0;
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

static void finish_cycle(bool preserve_deadline)
{
    yield_to_restart();
    ESP_ERROR_CHECK(rtc_gpio_init(BUTTON_GPIO));
    ESP_ERROR_CHECK(rtc_gpio_set_direction(BUTTON_GPIO, RTC_GPIO_MODE_INPUT_ONLY));
    ESP_ERROR_CHECK(rtc_gpio_pulldown_dis(BUTTON_GPIO));
    ESP_ERROR_CHECK(rtc_gpio_pullup_en(BUTTON_GPIO));
    // EXT1 is level-triggered. A held button must wake on release, not repeatedly on LOW.
    waiting_for_release = rtc_gpio_get_level(BUTTON_GPIO) == 0;
    ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(1ULL << BUTTON_GPIO,
        waiting_for_release ? ESP_EXT1_WAKEUP_ANY_HIGH : ESP_EXT1_WAKEUP_ANY_LOW));
    time_t now = time(NULL);
    if (!preserve_deadline) {
        timer_deadline = now + CONFIG_PROJECT_DEEP_SLEEP_INTERVAL_SEC;
        // A pending retry that became due during this wake uses the one-second minimum.
        if (retry_after != 0 && retry_after < timer_deadline) {
            timer_deadline = retry_after;
        }
    }
    time_t remaining = timer_deadline > now ? timer_deadline - now : 1;
    ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(remaining * 1000000ULL));
    uint64_t active_us = esp_timer_get_time();
    diagnostics.active_ms = active_us / 1000;
    total_active_us += active_us;
    yield_to_restart();
    rtc_wdt_disable();
    watchdog_marker = 0;
    yield_to_restart();
    esp_deep_sleep_start();
}

void app_main(void)
{
    init_restart_guard();
    uint32_t causes = esp_sleep_get_wakeup_causes();
    esp_reset_reason_t reset = esp_reset_reason();
    bool watchdog = reset == ESP_RST_WDT && watchdog_marker == SESSION_MAGIC &&
                    esp_rom_get_reset_reason(0) == RESET_REASON_CORE_RTC_WDT;
    arm_awake_watchdog();
    bool retained = session_magic == SESSION_MAGIC &&
                    (reset == ESP_RST_DEEPSLEEP || reset == ESP_RST_SW || watchdog);
    if (!retained) {
        diagnostics = (diagnostics_t){0};
        last_fault = HEALTHY;
        live_marker = 0;
        recovery_reading.level = UINT32_MAX;
        watchdog_until = 0;
        restart_guard = 0;
        session_magic = SESSION_MAGIC;
    }
    if ((unsigned)last_fault >= sizeof(reasons) / sizeof(reasons[0])) {
        last_fault = INVALID_STATE;
    }
    time_t now = time(NULL);
    if (retry_after <= now) {
        retry_after = 0;
    }
    if (watchdog) {
        diagnostics.awake_watchdogs++;
        watchdog_until = now + 60;
        ESP_LOGE(TAG, "Awake watchdog reset; deferring radio for 60 s");
    }
    if (watchdog_until > now && watchdog_until <= now + 60 && watchdog_until > retry_after) {
        retry_after = watchdog_until;
    }
    if (reset == ESP_RST_DEEPSLEEP) {
        wakeups++;
    } else {
        initialized = false;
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
    bool release_only = ext1 && waiting_for_release && !trap && !timer && !pulse;
    if (release_only && (!initialized || suspended)) {
        finish_cycle(true);
        return;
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
    fault_t fault = HEALTHY;
    bool starting = !initialized;
    if (!starting && (saved.level > LEVEL_UNKNOWN || saved_check != count_check(saved.count, saved.level))) {
        initialized = false;
        fault = INVALID_STATE;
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
                if (!release_only) {
                    try_report(&report, false);
                }
            }
            finish_cycle(release_only);
            return;
        }
        initialized = true;
        suspended = true;
        reading_t backup = recovery_reading;
        if (backup.level != UINT32_MAX) {
            if (backup.level > LEVEL_UNKNOWN || recovery_check != count_check(backup.count, backup.level)) {
                fault = INVALID_STATE;
            } else if (backup.count >= saved.count) {
                saved = backup;
            }
        }
        // RTC slow memory survives software and digital-core watchdog resets.
        // Reconcile the sealed ULP slot with NVS before reloading its binary.
        if (live_marker == SESSION_MAGIC) {
            stop_ulp();
            fault_t live_fault = snapshot(&saved);
            if (live_fault != HEALTHY) {
                fault = live_fault;
            }
        }
    } else if (err == ESP_OK) {
        reading_t persisted;
        err = restore(nvs, &persisted);
        if (err == ESP_OK && persisted.count > saved.count) {
            fault = REGRESSION;
            saved = persisted;
        }
    }

    consecutive_traps = trap ? consecutive_traps + 1 : 0;
    if (!suspended && fault == HEALTHY) {
        fault = trap ? snapshot(&saved) : probe_ulp(&saved);
    }
    if (trap) {
        record_fault(TRAP);
    }
    if (fault != HEALTHY) {
        record_fault(fault);
    }
    if (suspended || trap || fault != HEALTHY) {
        suspended = !recover(!suspended);
        report.recovery = suspended ? "FAILED" : "RECOVERED";
        if (!suspended && starting && !trap && fault == HEALTHY && !timer) {
            report.recovery = "STARTED";
        }
    } else {
        restart_guard = 0;
    }
    if (!suspended) {
        report.heartbeat = ulp_heartbeat;
        report.ulp_uptime_s = now >= ulp_start_time ? now - ulp_start_time : 0;
        report.gpio = ulp_raw_level;
    }

    saved_check = count_check(saved.count, saved.level);
    if (err == ESP_OK) {
        err = checkpoint(nvs, saved);
    }
    if (err != ESP_OK) {
        diagnostics.nvs_errors++;
        ESP_LOGE(TAG, "Checkpoint failed: %s", esp_err_to_name(err));
    }
    report.checkpointed = err == ESP_OK;
    report.count = saved.count;
    bool integrity_fault = fault == INVALID_STATE || fault == REGRESSION;
    bool defer_fault = integrity_fault && pulse && !manual && !trap && !timer && !suspended &&
                       !retry_after && time(NULL) < integrity_report_after;
    if (defer_fault) {
        // Repeated fault wakes must not keep pushing the next report into the future.
        if (timer_deadline > integrity_report_after) {
            timer_deadline = integrity_report_after;
        }
    } else if (!release_only) {
        try_report(&report, integrity_fault);
    }

    // A fault signalled while the CPU was reporting cannot wake it again.
    if (!suspended && !release_only) {
        yield_to_restart();
        fault = probe_ulp(&saved);
        if (fault != HEALTHY) {
            record_fault(fault);
            suspended = !recover(true);
            if (err == ESP_OK) {
                err = checkpoint(nvs, saved);
                if (err != ESP_OK) {
                    diagnostics.nvs_errors++;
                    ESP_LOGE(TAG, "Recovery checkpoint failed: %s", esp_err_to_name(err));
                }
            }
        }
        saved_check = count_check(saved.count, saved.level);
    }
    if (!suspended) {
        ESP_ERROR_CHECK(esp_sleep_enable_ulp_wakeup());
    }

    if (suspended && consecutive_traps < 3 && err == ESP_OK && restart_guard != RESTART_PENDING) {
        // The failed ULP is stopped; require a durable final reading before resetting.
        yield_to_restart();
        err = checkpoint(nvs, saved);
        if (err == ESP_OK) {
            nvs_close(nvs);
            yield_to_restart();
            restart_guard = RESTART_PENDING;
            esp_restart();
        }
        diagnostics.nvs_errors++;
        ESP_LOGE(TAG, "Restart checkpoint failed: %s", esp_err_to_name(err));
    }
    if (nvs) {
        nvs_close(nvs);
    }
    finish_cycle(release_only || defer_fault);
}
