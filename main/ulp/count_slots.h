#pragma once
#include <stdint.h>

// The main CPU and the ULP must agree on this layout in RTC memory.
// Slots 0 and 1 hold the last closed and open readings. Slot 2 is for startup.
#define LEVEL_UNKNOWN 2U
#define SLOT_COUNT 3U
#define COUNT_COPIES 3U

typedef struct {
    uint32_t count;
    uint32_t level;
} reading_t;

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
    switch (slot) {
    case SLOT_LOW: return 0;
    case SLOT_HIGH: return 1;
    case SLOT_UNKNOWN: return LEVEL_UNKNOWN;
    default: return UINT32_MAX;
    }
}

// Include the level so a count copied to the wrong slot fails the check.
static inline uint32_t count_check(uint32_t count, uint32_t level)
{
    return count ^ (0xD3715A29U + level);
}

// Each group of three slots is one copy. Publish the selector only after
// writing all copies and the check word, so readers never see half an edge.
static inline void publish_reading(volatile uint32_t *counts, volatile uint32_t *checks,
                                   volatile uint32_t *selector, reading_t reading)
{
    counts[reading.level] = reading.count;
    counts[reading.level + SLOT_COUNT] = reading.count;
    counts[reading.level + 2 * SLOT_COUNT] = reading.count;
    checks[reading.level] = count_check(reading.count, reading.level);
    *selector = encode_slot(reading.level);
}
