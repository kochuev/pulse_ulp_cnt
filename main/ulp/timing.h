#pragma once
#include <stdint.h>

#define ULP_SLEEP_US 20000U
#define GPIO_SETTLE_US 500U
#define STABLE_SAMPLES 3U
#define LEVEL_UNKNOWN 2U

static inline uint32_t count_check(uint32_t count, uint32_t level)
{
    return count ^ (0xD3715A29U + level);
}
