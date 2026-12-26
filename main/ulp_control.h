#pragma once

#include "esp_err.h"
#include "ulp/count_slots.h"

typedef enum { HEALTHY, TRAP, STALL, REGRESSION, INVALID_STATE } fault_t;

// Loading the program clears its memory. Save the last reading before calling this.
esp_err_t counter_start(reading_t reading);
void counter_stop(void);

// Pass the last trusted reading. A correctable fault can advance it and still
// return INVALID_STATE: the count is safe, but the ULP needs a restart.
fault_t counter_snapshot(reading_t *reading);
fault_t counter_probe(reading_t *reading);
fault_t counter_verify_start(reading_t *reading);
uint32_t counter_heartbeat(void);
uint32_t counter_gpio(void);
