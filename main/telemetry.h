#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t hangs;
    uint32_t traps;
    uint32_t failures;
    uint32_t nvs_errors;
    uint32_t active_ms;
} diagnostics_t;

typedef struct {
    diagnostics_t diagnostics;
    uint32_t count;
    uint32_t heartbeat;
    uint32_t gpio;
    const char *wake;
    const char *reset;
    const char *recovery;
    bool checkpointed;
} report_t;

void publish_report(const report_t *report);
