#include <assert.h>
#include <setjmp.h>
#include <string.h>
#include <time.h>
#include "../main/telemetry.h"

static bool pin, pullup;
static int wakes;
#define CONFIG_ULP_WAKEUP_PULSE_COUNT 10
#define CONFIG_PROJECT_DEEP_SLEEP_INTERVAL_SEC 900
#define ulp_riscv_gpio_init(x) ((void)0)
#define ulp_riscv_gpio_input_enable(x) ((void)0)
#define ulp_riscv_gpio_pullup(x) (pullup = true)
#define ulp_riscv_gpio_pulldown_disable(x) ((void)0)
#define ulp_riscv_gpio_pullup_disable(x) (pullup = false)
#define ulp_riscv_delay_cycles(x) ((void)0)
#define ulp_riscv_gpio_get_level(x) (assert(pullup), pin)
#define ulp_riscv_wakeup_main_processor() (++wakes)
#define main sample
#include "../main/ulp/main.c"
#undef main

static void samples(bool high, unsigned n)
{
    pin = high;
    while (n--) {
        sample();
        assert(!pullup);
    }
}

typedef int esp_err_t, nvs_handle_t, esp_reset_reason_t;
enum { ESP_OK, ESP_ERR_NVS_NOT_FOUND, ESP_ERR_INVALID_STATE, ESP_ERR_TIMEOUT };
enum { ESP_RST_POWERON, ESP_RST_SW, ESP_RST_DEEPSLEEP, ESP_RST_BROWNOUT, ESP_RST_PANIC,
       ESP_RST_TASK_WDT, ESP_RST_INT_WDT, ESP_RST_WDT };
enum { BOOT, ESP_SLEEP_WAKEUP_TIMER, ESP_SLEEP_WAKEUP_ULP, ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG,
       ESP_SLEEP_WAKEUP_EXT1, REBOOT, TIMER_AND_TRAP, BUTTON_AND_TRAP, WATCHDOG };
enum { ESP_EXT1_WAKEUP_ANY_LOW, ESP_EXT1_WAKEUP_ANY_HIGH };
static bool pressed;
static int button_mode, reports;
static uint64_t timer_us;
static int cause, reset, loads, writes, read_error, commit_error;
static bool stopped, reset_done, broken, has_reading;
static bool watchdog_armed, interrupt_report, fail_final_read, brief_progress;
static bool stall_until_reload, fault_during_report, reset_in_load;
static bool reset_in_probe;
static unsigned sleep_setup_seconds;
static uint64_t stored;
static jmp_buf exit_point;
static report_t last;

static int load(void)
{
    assert(stopped && reset_done);
    reset_done = false;
    loads++;
    heartbeat = consecutive = 0;
    stall_until_reload = false;
    raw_level = LEVEL_UNKNOWN;
    stable_level = SLOT_UNKNOWN;
    memset((void *)counts, 0, sizeof(counts));
    memset((void *)checks, 0, sizeof(checks));
    state_fault = 0;
    if (reset_in_load) {
        reset_in_load = false;
        longjmp(exit_point, 4);
    }
    return ESP_OK;
}

#define ulp_stable_level stable_level
#define ulp_checks checks
#define ulp_state_fault state_fault
static volatile uint32_t *ulp_counts = counts;
#define ulp_raw_level raw_level
static const volatile uint32_t *shared_heartbeat = &heartbeat;
#define ulp_heartbeat (*shared_heartbeat)
#define ulp_riscv_timer_stop() (stopped = true)
#define ulp_riscv_reset() (assert(stopped), reset_done = true)
#define ulp_riscv_load_binary(a,b) load()
#define ulp_set_wakeup_period(a,b) ESP_OK
#define ulp_riscv_run() (stopped = false, ESP_OK)
#define RTC_DATA_ATTR
#define RTC_NOINIT_ATTR
#define ESP_LOGE(...) ((void)0)
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGW(...) ((void)0)
#define ESP_ERROR_CHECK(x) assert((x) == ESP_OK)
#define esp_rom_delay_us(x) ((void)0)
static void simulate_delay(void)
{
    if (reset_in_probe && loads == 2) {
        reset_in_probe = false;
        samples(false, 3);
        longjmp(exit_point, 5);
    }
    samples(pin, broken || stall_until_reload || (brief_progress && heartbeat) ? 0 : 3);
}
#define vTaskDelay(x) simulate_delay()
#define esp_sleep_get_wakeup_causes() current_causes()
#define esp_reset_reason() current_reset()
#define esp_sleep_pd_config(a,b) ESP_OK
#define esp_sleep_enable_timer_wakeup(t) (timer_us = (t), ESP_OK)
#define GPIO_NUM_0 0
#define rtc_gpio_init(pin) (clock_s += sleep_setup_seconds, ESP_OK)
#define rtc_gpio_set_direction(pin,mode) ESP_OK
#define rtc_gpio_pulldown_dis(pin) ESP_OK
#define rtc_gpio_pullup_en(pin) ESP_OK
#define rtc_gpio_get_level(pin) (!pressed)
#define esp_sleep_enable_ext1_wakeup_io(mask,mode) (assert((mask) == 1), button_mode = (mode), ESP_OK)
#define esp_sleep_enable_ulp_wakeup() (assert(!stopped), ESP_OK)
static time_t clock_s = 100;
#define time(out) clock_s
#define esp_timer_get_time() 1750000
#define RESET_REASON_CORE_RTC_WDT 9
#define esp_rom_get_reset_reason(cpu) (cause == WATCHDOG ? RESET_REASON_CORE_RTC_WDT : 0)
#define rtc_wdt_protect_off() ((void)0)
#define rtc_wdt_protect_on() ((void)0)
#define rtc_wdt_disable() (watchdog_armed = false)
#define rtc_wdt_set_stage(stage,action) ESP_OK
#define rtc_wdt_set_time(stage,ms) (assert((ms) == 30000), ESP_OK)
#define rtc_wdt_enable() (watchdog_armed = true)
#define esp_deep_sleep_start() (assert(!watchdog_armed), longjmp(exit_point, 1))
#define esp_restart() longjmp(exit_point, 2)
#define nvs_flash_init() ESP_OK
#define nvs_open(a,b,out) (*(out) = 1, ESP_OK)
#define nvs_close(n) ((void)0)
#define nvs_get_u64(n,k,out) (read_error ? read_error : has_reading ? (*(out) = stored, ESP_OK) : ESP_ERR_NVS_NOT_FOUND)
#define nvs_get_u32(n,k,out) (*(out) = 101167, ESP_OK)
#define nvs_set_u64(n,k,v) (writes++, has_reading = true, stored = (v), ESP_OK)
#define nvs_commit(n) commit_error
static uint32_t current_causes(void)
{
    if (cause == BUTTON_AND_TRAP) {
        return (1U << ESP_SLEEP_WAKEUP_EXT1) | (1U << ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG);
    }
    if (cause == TIMER_AND_TRAP) {
        return (1U << ESP_SLEEP_WAKEUP_TIMER) | (1U << ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG);
    }
    return 1U << cause;
}
static int current_reset(void) { return reset; }
static report_result_t network;
void init_restart_guard(void) {}
void yield_to_restart(void) {}
report_result_t publish_report(const report_t *report)
{
    assert(watchdog_armed);
    reports++;
    last = *report;
    if (fault_during_report) {
        fault_during_report = false;
        samples(false, 5);
        samples(true, 5);
        raw_level = UINT32_MAX;
        samples(true, 1);
        assert(state_fault);
    }
    if (fail_final_read) {
        read_error = ESP_ERR_INVALID_STATE;
    }
    if (interrupt_report) {
        interrupt_report = false;
        samples(false, 5);
        samples(true, 5);
        longjmp(exit_point, 3);
    }
    return network;
}
#include "../main/reading_store.c"
#include "../main/ulp_control.c"
#include "../main/pulse_cnt_main.c"

static int wake(int reason)
{
    cause = reason;
    reset = reason == BOOT ? ESP_RST_POWERON : reason == REBOOT ? ESP_RST_SW :
            reason == WATCHDOG ? ESP_RST_WDT : ESP_RST_DEEPSLEEP;
    if (reset != ESP_RST_DEEPSLEEP) {
        initialized = false;
        saved = (reading_t){0};
        retry_after = 0;
        integrity_report_after = 0;
    }
    int result = setjmp(exit_point);
    if (!result) {
        app_main();
    }
    return result;
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const char *scenario = argv[1];
    if (!strcmp(scenario, "storage")) {
        read_error = ESP_ERR_INVALID_STATE;
        assert(wake(BOOT) == 1);
        assert(!writes && !loads && !last.checkpointed);
        read_error = 0;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1);
        assert(last.count == 101167);
        assert(last.total_active_s == 1 && last.wakeups == 1);
        return 0;
    }
    assert(wake(BOOT) == 1);
    assert(last.count == 101167 && last.checkpointed && decode_slot(stable_level) == 0);
    if (!strcmp(scenario, "backoff")) {
        const unsigned delays[] = {60, 120, 240, 480, 960, 1800, 1800};
        for (unsigned i = 0; i < sizeof(delays) / sizeof(delays[0]); i++) {
            network = i == 0 ? REPORT_WIFI_FAILED : REPORT_MQTT_FAILED;
            samples(true, 5);
            assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1);
            assert(reports == i + 2 && last.consecutive_failures == i);
            unsigned first = delays[i] > 900 ? 900 : delays[i];
            assert(timer_us == first * 1000000ULL);
            if (delays[i] > first) {
                clock_s += first;
                samples(true, 5);
                assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && reports == i + 2);
                assert(timer_us == (delays[i] - first) * 1000000ULL);
                clock_s -= first;
            }
            clock_s += delays[i];
        }
        network = REPORT_OK;
        samples(true, 5);
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && timer_us == 900000000);
        assert(last.wifi_failures == 1 && last.mqtt_failures == 6 && last.consecutive_failures == 7);
        network = REPORT_WIFI_FAILED;
        samples(true, 5);
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && timer_us == 60000000);
        assert(last.consecutive_failures == 0);
        int before = reports;
        clock_s += 10;
        samples(false, 5);
        assert(wake(ESP_SLEEP_WAKEUP_ULP) == 1 && reports == before && timer_us == 50000000);
        assert((uint32_t)stored == 101168);
        network = REPORT_OK;
        assert(wake(ESP_SLEEP_WAKEUP_EXT1) == 1 && reports == before + 1);
        assert(last.manual && last.wifi_failures == 2 && timer_us == 900000000);
        return 0;
    }
    if (!strcmp(scenario, "button")) {
        assert(button_mode == ESP_EXT1_WAKEUP_ANY_LOW);
        pressed = true;
        assert(wake(ESP_SLEEP_WAKEUP_EXT1) == 1);
        assert(last.manual && !strcmp(last.wake, "BUTTON") && reports == 2);
        assert(loads == 1 && !last.diagnostics.hangs && button_mode == ESP_EXT1_WAKEUP_ANY_HIGH);
        samples(true, 5);
        samples(false, 5);
        clock_s += 15;
        pressed = false;
        assert(wake(ESP_SLEEP_WAKEUP_EXT1) == 1);
        assert(reports == 2 && timer_us == 885000000 && button_mode == ESP_EXT1_WAKEUP_ANY_LOW);
        assert(wake(ESP_SLEEP_WAKEUP_EXT1) == 1);
        assert(last.manual && last.count == 101168 && last.ulp_uptime_s == 15 && loads == 1);
        assert(wake(BUTTON_AND_TRAP) == 1);
        assert(last.manual && !strcmp(last.wake, "TRAP") && loads == 2);
        return 0;
    }
    samples(true, 5);
    if (!strcmp(scenario, "software_reset") || !strcmp(scenario, "watchdog")) {
        interrupt_report = true;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 3);
        assert((uint32_t)stored == 101167 && counts[decode_slot(stable_level)] == 101168);
        if (!strcmp(scenario, "watchdog")) {
            assert(wake(WATCHDOG) == 1 && reports == 2 && timer_us == 60000000);
            assert((uint32_t)stored == 101168);
            clock_s += 60;
            samples(true, 4);
            assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && last.diagnostics.awake_watchdogs == 1);
        } else {
            assert(wake(REBOOT) == 1 && last.diagnostics.awake_watchdogs == 0);
        }
        assert(last.count == 101168 && last.checkpointed);
    } else if (!strcmp(scenario, "probe_reset")) {
        reset_in_probe = true;
        assert(wake(ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG) == 5);
        assert(counts[decode_slot(stable_level)] == 101168 && (uint32_t)stored == 101167);
        pin = true; // The switch reopened before reboot; the edge cannot be replayed.
        assert(wake(REBOOT) == 1 && last.count == 101168 && (uint32_t)stored == 101168);
    } else if (!strcmp(scenario, "retry_boundary")) {
        network = REPORT_WIFI_FAILED;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && timer_us == 60000000);
        clock_s += 59;
        sleep_setup_seconds = 1;
        network = REPORT_OK;
        assert(wake(ESP_SLEEP_WAKEUP_ULP) == 1 && reports == 2 && timer_us == 1000000);
        sleep_setup_seconds = 0;
        clock_s++;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && reports == 3 && timer_us == 900000000);
    } else if (!strcmp(scenario, "watchdog_restart")) {
        interrupt_report = true;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 3);
        broken = true;
        assert(wake(WATCHDOG) == 2 && reports == 2);
        clock_s += 7;
        broken = false;
        assert(wake(REBOOT) == 1 && reports == 2 && timer_us == 53000000);
        clock_s += 53;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && reports == 3 && last.count == 101168);
    } else if (!strcmp(scenario, "reload_reset") || !strcmp(scenario, "bad_backup")) {
        for (int i = 0; i < 5; ++i) {
            samples(false, 5);
            samples(true, 5);
        }
        stall_until_reload = reset_in_load = true;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 4 && (uint32_t)stored == 101167);
        bool corrupt = !strcmp(scenario, "bad_backup");
        if (corrupt) {
            recovery_reading.count ^= 1;
        }
        assert(wake(REBOOT) == 1 && last.checkpointed);
        assert(last.count == (corrupt ? 101167 : 101172) && (uint32_t)stored == last.count);
        assert(last.diagnostics.invalid_states == (unsigned)corrupt);
    } else if (!strcmp(scenario, "report_fault")) {
        fault_during_report = true;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1);
        assert(reports == 2 && loads == 2 && !state_fault && !stopped);
        assert((uint32_t)stored == 101168 && diagnostics.invalid_states == 1);
        samples(false, 5);
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && last.count == 101169);
        assert(!strcmp(last.last_recovery, "INVALID_STATE"));
    } else if (!strcmp(scenario, "selector")) {
        for (int i = 0; i < 5; ++i) {
            samples(false, 5);
            samples(true, 5);
        }
        assert((uint32_t)stored == 101167);
        int before = wakes;
        stable_level ^= 1;
        samples(false, 5);
        assert(state_fault && wakes == before + 1);
        assert(wake(ESP_SLEEP_WAKEUP_ULP) == 1 && last.count == 101173);
        assert(last.diagnostics.invalid_states == 1 && !state_fault);
        clock_s += 60;
        samples(true, 5);
        samples(false, 5);
        stable_level ^= 1U << 31;
        samples(false, 1);
        assert(wake(ESP_SLEEP_WAKEUP_ULP) == 1 && last.count == 101174);
        assert(last.diagnostics.invalid_states == 2 && !state_fault);
    } else if (!strcmp(scenario, "selector_bad_count")) {
        counts[1] = 999999;
        counts[1 + SLOT_COUNT] = 999999;
        stable_level ^= 1;
        samples(true, 1);
        assert(wake(ESP_SLEEP_WAKEUP_ULP) == 1 && last.count == 101167);
        assert(last.diagnostics.invalid_states == 1);
    } else if (!strcmp(scenario, "corrupt_raw")) {
        samples(false, 5);
        samples(true, 5);
        raw_level = UINT32_MAX;
        samples(true, 1);
        assert(state_fault && wake(ESP_SLEEP_WAKEUP_ULP) == 1);
        assert(last.count == 101168 && last.diagnostics.invalid_states == 1);
        assert(last.checkpointed && (uint32_t)stored == 101168);
    } else if (!strcmp(scenario, "corrupt_saved")) {
        saved.count = 999999;
        samples(false, 5);
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1);
        assert(last.count == 101168 && last.diagnostics.invalid_states == 1);
        assert(last.checkpointed && (uint32_t)stored == 101168);
    } else if (!strcmp(scenario, "regression")) {
        uint32_t slot = decode_slot(stable_level);
        publish_reading(counts, checks, &stable_level, (reading_t){1, slot});
        samples(true, 4);
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1);
        assert(last.diagnostics.regressions == 1 && !strcmp(last.last_recovery, "COUNTER_REGRESSION"));
        assert(last.count == 101167 && last.checkpointed && loads == 2);
        samples(false, 5);
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && last.count == 101168);
    } else if (!strcmp(scenario, "count_vote")) {
        for (unsigned copy = 0; copy < 3; ++copy) {
            for (int i = 0; i < 5; ++i) {
                samples(false, 5);
                samples(true, 5);
            }
            counts[1 + copy * SLOT_COUNT] ^= 1;
            samples(true, 1);
            assert(state_fault && wake(ESP_SLEEP_WAKEUP_ULP) == 1);
            assert(last.count == 101172 + 5 * copy && (uint32_t)stored == last.count);
            assert(last.diagnostics.invalid_states == copy + 1 && !state_fault);
            clock_s += 60;
        }
    } else if (!strcmp(scenario, "check_bit") || !strcmp(scenario, "check_multiple") ||
               !strcmp(scenario, "check_and_count")) {
        for (int i = 0; i < 2; ++i) {
            samples(false, 5);
            samples(true, 5);
        }
        checks[1] ^= !strcmp(scenario, "check_multiple") ? 3U : 1U;
        if (!strcmp(scenario, "check_and_count")) {
            counts[1 + SLOT_COUNT] ^= 1U;
        }
        samples(true, 1);
        assert(state_fault && wake(ESP_SLEEP_WAKEUP_ULP) == 1);
        uint32_t expected = !strcmp(scenario, "check_bit") ? 101169 : 101167;
        assert(last.count == expected && (uint32_t)stored == expected);
        assert(last.diagnostics.invalid_states == 1 && !state_fault);
        assert(checks[1] == count_check(expected, 1));
        samples(false, 5);
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && last.count == expected + 1);
    } else if (!strcmp(scenario, "no_majority")) {
        samples(false, 5);
        samples(true, 5);
        counts[1 + SLOT_COUNT]++;
        counts[1 + 2 * SLOT_COUNT] += 2;
        samples(true, 1);
        assert(state_fault && wake(ESP_SLEEP_WAKEUP_ULP) == 1);
        assert(last.count == 101167 && last.diagnostics.invalid_states == 1);
    } else if (!strcmp(scenario, "fault_cooldown")) {
        for (unsigned i = 0; i < 8; ++i) {
            samples(false, 5);
            samples(true, 5);
            raw_level = UINT32_MAX;
            samples(true, 1);
            assert(state_fault && wake(ESP_SLEEP_WAKEUP_ULP) == 1);
            assert(!stopped && !state_fault && reports == 2);
            assert((uint32_t)stored == 101168 + i && diagnostics.invalid_states == i + 1);
            if (i) {
                assert(timer_us == (60 - i) * 1000000ULL);
            }
            clock_s++;
        }
        clock_s += 52;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && reports == 3);
        assert(last.count == 101175 && last.diagnostics.invalid_states == 8);
    } else if (!strcmp(scenario, "fault_override")) {
        raw_level = UINT32_MAX;
        samples(true, 1);
        assert(wake(ESP_SLEEP_WAKEUP_ULP) == 1 && reports == 2);
        samples(false, 5);
        assert(wake(ESP_SLEEP_WAKEUP_ULP) == 1 && reports == 3);
        raw_level = UINT32_MAX;
        samples(false, 1);
        assert(wake(ESP_SLEEP_WAKEUP_EXT1) == 1 && reports == 4 && last.manual);
    } else if (!strcmp(scenario, "invalid") || !strcmp(scenario, "corrupt_count")) {
        if (!strcmp(scenario, "invalid")) {
            stable_level = UINT32_MAX;
        } else {
            counts[decode_slot(stable_level)] = 999999;
        }
        samples(true, 6);
        assert(state_fault && wakes == 1);
        assert(wake(ESP_SLEEP_WAKEUP_ULP) == 1);
        assert(last.count == 101167 && last.diagnostics.invalid_states == 1 && !state_fault);
        assert(!strcmp(last.recovery, "RECOVERED") && !strcmp(last.last_recovery, "INVALID_STATE"));
    } else if (!strcmp(scenario, "brief_progress") || !strcmp(scenario, "restart_checkpoint")) {
        brief_progress = true;
        fail_final_read = !strcmp(scenario, "restart_checkpoint");
        assert(wake(ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG) == (fail_final_read ? 1 : 2));
        assert(loads == 4 && stopped && !strcmp(last.recovery, "FAILED"));
        if (fail_final_read) {
            assert(diagnostics.nvs_errors == 1 && restart_guard == 0);
        }
    } else if (!strcmp(scenario, "uptime")) {
        assert(!last.uptime_s && !last.ulp_uptime_s && !last.wakeups && !last.total_active_s);
        clock_s += 900;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1);
        assert(last.uptime_s == 900 && last.ulp_uptime_s == 900);
        assert(last.wakeups == 1 && last.total_active_s == 1);
        clock_s += 35;
        assert(wake(ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG) == 1);
        assert(last.uptime_s == 935 && !last.ulp_uptime_s);
        assert(last.wakeups == 2 && last.total_active_s == 3);
        samples(true, 5);
        clock_s += 20;
        assert(wake(ESP_SLEEP_WAKEUP_ULP) == 1);
        assert(last.uptime_s == 955 && last.ulp_uptime_s == 20);
        assert(last.wakeups == 3 && last.total_active_s == 5);
        initialized = false;
        assert(wake(REBOOT) == 1);
        assert(!last.uptime_s && !last.ulp_uptime_s && !last.wakeups && !last.total_active_s);
    } else if (!strcmp(scenario, "bounce")) {
        samples(false, 2);
        samples(true, 1);
        samples(false, 1);
        samples(true, 5);
        assert(counts[decode_slot(stable_level)] == 101167);
        samples(false, 200);
        assert(counts[decode_slot(stable_level)] == 101168);
    } else if (!strcmp(scenario, "threshold")) {
        for (int i = 0; i < 10; i++) {
            samples(false, 5);
            samples(true, 93);
        }
        assert(wakes == 1 && counts[decode_slot(stable_level)] == 101177);
    } else if (!strcmp(scenario, "trap")) {
        samples(false, 4);
        assert(wake(TIMER_AND_TRAP) == 1);
        assert(!strcmp(last.wake, "TRAP"));
        assert(loads == 2 && last.count == 101168 && last.diagnostics.traps == 1);
        assert(wake(ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG) == 1);
        assert(wake(ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG) == 1);
        assert(stopped && last.diagnostics.failures == 1);
    } else if (!strcmp(scenario, "stall")) {
        stall_until_reload = true;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1 && loads == 2);
        assert(last.diagnostics.hangs == 1 && last.heartbeat >= 2);
    } else if (!strcmp(scenario, "retries")) {
        broken = true;
        assert(wake(ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG) == 2);
        assert(stopped && loads == 4 && last.checkpointed);
        initialized = false;
        assert(wake(REBOOT) == 1);
        assert(stopped && loads == 7 && last.diagnostics.failures == 2);
    } else if (!strcmp(scenario, "commit")) {
        broken = true;
        commit_error = ESP_ERR_INVALID_STATE;
        assert(wake(ESP_SLEEP_WAKEUP_COCPU_TRAP_TRIG) == 1);
        assert(!last.checkpointed && last.diagnostics.nvs_errors == 1);
        commit_error = 0;
        broken = false;
        assert(wake(ESP_SLEEP_WAKEUP_TIMER) == 1);
        assert(last.checkpointed && writes == 3);
    } else {
        assert(false);
    }
}
