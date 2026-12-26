#pragma once
#include <stdint.h>

#define ULP_SLEEP_US 20000U
#define GPIO_SETTLE_US 500U
#define STABLE_SAMPLES 3U
#define LEVEL_UNKNOWN 2U
#define SLOT_COUNT 3U

// Publish the slot selector in one word. No single bit flip selects another slot.
#define SLOT_LOW 0xAAAAAAAAU
#define SLOT_HIGH 0x55555555U
#define SLOT_UNKNOWN 0xCCCCCCCCU

static inline uint32_t encode_slot(uint32_t level)
{
    return level == 0 ? SLOT_LOW : level == 1 ? SLOT_HIGH : SLOT_UNKNOWN;
}

static inline uint32_t decode_slot(uint32_t slot)
{
    return slot == SLOT_LOW ? 0 : slot == SLOT_HIGH ? 1 : slot == SLOT_UNKNOWN ? LEVEL_UNKNOWN : UINT32_MAX;
}

static inline uint32_t count_check(uint32_t count, uint32_t level)
{
    return count ^ (0xD3715A29U + level);
}

static inline void write_count(volatile uint32_t *counts, uint32_t level, uint32_t count)
{
    counts[level] = count;
    counts[level + SLOT_COUNT] = count;
    counts[level + 2 * SLOT_COUNT] = count;
}
