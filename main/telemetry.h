#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t hangs;
    uint32_t traps;
    uint32_t failures;
    uint32_t nvs_errors;
    uint32_t active_ms;
    uint32_t regressions;
    uint32_t invalid_states;
    uint32_t awake_watchdogs;
} diagnostics_t;

typedef struct {
    diagnostics_t diagnostics;
    uint32_t wifi_failures;
    uint32_t mqtt_failures;
    uint32_t consecutive_failures;
    uint32_t count;
    uint32_t heartbeat;
    uint32_t gpio;
    uint32_t uptime_s;
    uint32_t ulp_uptime_s;
    uint32_t wakeups;
    uint32_t total_active_s;
    const char *wake;
    const char *reset;
    const char *recovery;
    const char *last_recovery;
    bool checkpointed;
    bool manual;
} report_t;

typedef enum { REPORT_OK, REPORT_WIFI_FAILED, REPORT_MQTT_FAILED } report_result_t;

report_result_t publish_report(const report_t *report);
void init_restart_guard(void);
void yield_to_restart(void);
