#include <stdbool.h>
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ulp_riscv.h"
#include "ulp_main.h"
#include "ulp/timing.h"
#include "ulp_control.h"

extern const uint8_t ulp_main_bin_start[] asm("_binary_ulp_main_bin_start");
extern const uint8_t ulp_main_bin_end[] asm("_binary_ulp_main_bin_end");

#define PROBE_MS 80

// The generated header does not mark shared words volatile. The ULP can
// change them while the main CPU is reading them or waiting for a sample.
uint32_t counter_heartbeat(void)
{
    const volatile uint32_t *value = &ulp_heartbeat;
    return *value;
}

uint32_t counter_gpio(void)
{
    const volatile uint32_t *value = &ulp_raw_level;
    return *value;
}

void counter_stop(void)
{
    ulp_riscv_timer_stop();
    ulp_riscv_reset();
    esp_rom_delay_us(20);
}

esp_err_t counter_start(reading_t reading)
{
    if (reading.level > LEVEL_UNKNOWN) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = ulp_riscv_load_binary(ulp_main_bin_start, ulp_main_bin_end - ulp_main_bin_start);
    if (err != ESP_OK) {
        return err;
    }
    publish_reading(ulp_counts, ulp_checks, &ulp_stable_level, reading);
    err = ulp_set_wakeup_period(0, ULP_SLEEP_US);
    return err == ESP_OK ? ulp_riscv_run() : err;
}

// Only the main CPU repairs a selector. The ULP must stop rather than guess
// which slot to update. Never guess a level for the startup slot.
static uint32_t repair_selector(uint32_t selector)
{
    if (__builtin_popcount(selector ^ SLOT_LOW) == 1) {
        return 0;
    }
    if (__builtin_popcount(selector ^ SLOT_HIGH) == 1) {
        return 1;
    }
    return UINT32_MAX;
}

fault_t counter_snapshot(reading_t *reading)
{
    const volatile uint32_t *level = &ulp_stable_level;
    const volatile uint32_t *counts = ulp_counts;
    const volatile uint32_t *slot_checks = ulp_checks;
    const volatile uint32_t *fault = &ulp_state_fault;
    for (int attempt = 0; attempt < 3; ++attempt) {
        uint32_t selector = *level;
        uint32_t current = decode_slot(selector);
        bool corrected = current > LEVEL_UNKNOWN;
        if (corrected) {
            current = repair_selector(selector);
        }
        if (current >= LEVEL_UNKNOWN) {
            return INVALID_STATE;
        }
        uint32_t count = counts[current];
        uint32_t second = counts[current + SLOT_COUNT];
        uint32_t third = counts[current + 2 * SLOT_COUNT];
        uint32_t check = slot_checks[current];
        // If the switch changed during the read, start over with the new slot.
        if (*level != selector) {
            continue;
        }
        // Two copies must agree on the whole count. Never combine bits from
        // three different values to invent a reading.
        if (count != second || count != third) {
            corrected = true;
            if (second == third) {
                count = second;
            } else if (count != second && count != third) {
                return INVALID_STATE;
            }
        }
        uint32_t check_error = check ^ count_check(count, current);
        if (check_error) {
            // Only repair a check bit if the selector and all three counts were intact.
            if (corrected || __builtin_popcount(check_error) != 1) {
                return INVALID_STATE;
            }
            corrected = true;
        }
        if (count < reading->count) {
            return REGRESSION;
        }
        // A bad raw sample does not undo an edge that was already confirmed.
        *reading = (reading_t){count, current};
        return corrected || *fault || counter_gpio() > 1 ? INVALID_STATE : HEALTHY;
    }
    return INVALID_STATE;
}

fault_t counter_probe(reading_t *reading)
{
    // Progress since the last wake is not enough: the ULP may have stopped since then.
    uint32_t before = counter_heartbeat();
    vTaskDelay(pdMS_TO_TICKS(PROBE_MS));
    fault_t fault = counter_snapshot(reading);
    return fault == HEALTHY && counter_heartbeat() == before ? STALL : fault;
}

fault_t counter_verify_start(reading_t *reading)
{
    // A few early samples can hide a failed restart. Require progress in both windows.
    vTaskDelay(pdMS_TO_TICKS(PROBE_MS));
    uint32_t first = counter_heartbeat();
    vTaskDelay(pdMS_TO_TICKS(PROBE_MS));
    fault_t fault = counter_snapshot(reading);
    if (counter_heartbeat() <= first || (first < 2 && fault == HEALTHY)) {
        return STALL;
    }
    return fault;
}
