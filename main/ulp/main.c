/*
 * ULP-RISC-V pulse counter with edge detection and debounce.
 * Optional LED flash and UART debug output (controlled by ULP_DEBUG_ENABLED).
 * Wakes the main CPU at the configured pulse threshold.
 */

#include <stdint.h>
#include <stdbool.h>
#include "ulp_riscv.h"
#include "ulp_riscv_gpio.h"
#include "ulp_riscv_utils.h"
#include "soc/rtc_cntl_reg.h"
#include "sdkconfig.h"
#include "count_slots.h"
#include "timing.h"

#if CONFIG_ULP_DEBUG_ENABLED
#include "ulp_riscv_print.h"
#include "ulp_riscv_uart_ulp_core.h"
#endif

//--------------------------------------------------
// Configuration
//--------------------------------------------------
#define PULSE_GPIO      GPIO_NUM_21
#define LED_GPIO        GPIO_NUM_15
#define UART_TXD_GPIO   GPIO_NUM_5

//--------------------------------------------------
// Shared variables (visible to main CPU)
//--------------------------------------------------
volatile uint32_t counts[COUNT_COPIES * SLOT_COUNT];
volatile uint32_t checks[SLOT_COUNT];
volatile uint32_t state_fault;
volatile uint32_t stable_level = SLOT_UNKNOWN;
volatile uint32_t raw_level = LEVEL_UNKNOWN;
volatile uint32_t heartbeat = 0;
static uint32_t consecutive;

//--------------------------------------------------
// Debug/LED support (optional)
//--------------------------------------------------
#if CONFIG_ULP_DEBUG_ENABLED
static ulp_riscv_uart_t s_print_uart;

static void ulp_debug_init(void)
{
    ulp_riscv_uart_cfg_t cfg = {
        .tx_pin = UART_TXD_GPIO,
    };
    ulp_riscv_uart_init(&s_print_uart, &cfg);
    ulp_riscv_print_install((putc_fn_t)ulp_riscv_uart_putc, &s_print_uart);

    ulp_riscv_gpio_init(LED_GPIO);
    ulp_riscv_gpio_output_enable(LED_GPIO);
    ulp_riscv_gpio_output_level(LED_GPIO, false);
}

static inline void ulp_debug_led_on(void)   { ulp_riscv_gpio_output_level(LED_GPIO, true);  }
static inline void ulp_debug_led_off(void)  { ulp_riscv_gpio_output_level(LED_GPIO, false); }

static void ulp_debug_print_pulse(uint32_t count)
{
    ulp_riscv_print_str("Pulse #");
    ulp_riscv_print_hex(count);
    ulp_riscv_print_str("\n");
}
#else
#define ulp_debug_init()           ((void)0)
#define ulp_debug_led_on()         ((void)0)
#define ulp_debug_led_off()        ((void)0)
#define ulp_debug_print_pulse(x)   ((void)0)
#endif

//--------------------------------------------------
// Main
//--------------------------------------------------
int main(void)
{
    // Signal a bad reading only once. The main CPU will choose a safe count.
    if (state_fault) {
        return 0;
    }
    // Check the selector before using it as an array index.
    uint32_t previous = decode_slot(stable_level);
    uint32_t previous_count = previous < SLOT_COUNT ? counts[previous] : 0;
    if (previous >= SLOT_COUNT || raw_level > LEVEL_UNKNOWN ||
        counts[previous + SLOT_COUNT] != previous_count ||
        counts[previous + 2 * SLOT_COUNT] != previous_count ||
        checks[previous] != count_check(previous_count, previous)) {
        state_fault = 1;
        ulp_riscv_wakeup_main_processor();
        return 0;
    }
    ulp_debug_init();

    // Leave the pull-up off between samples to save power when the switch is closed.
    ulp_riscv_gpio_init(PULSE_GPIO);
    ulp_riscv_gpio_input_enable(PULSE_GPIO);
    ulp_riscv_gpio_pullup(PULSE_GPIO);
    ulp_riscv_gpio_pulldown_disable(PULSE_GPIO);

    ulp_riscv_delay_cycles(GPIO_SETTLE_US * ULP_RISCV_CYCLES_PER_US);
    uint32_t level = ulp_riscv_gpio_get_level(PULSE_GPIO);
    ulp_riscv_gpio_pullup_disable(PULSE_GPIO);

    // A bounce starts the run of matching samples over.
    if (raw_level != level) {
        raw_level = level;
        consecutive = 0;
    }
    bool wake = false;
    if (level != previous && ++consecutive >= STABLE_SAMPLES) {
        // A closed switch at first boot is a baseline, not a new pulse.
        bool falling = previous == 1 && level == 0;
        uint32_t count = previous_count + falling;
        // Never let a full counter wrap to zero and look like a new meter.
        if (falling && !count) {
            state_fault = 1;
            ulp_riscv_wakeup_main_processor();
            return 0;
        }
        publish_reading(counts, checks, &stable_level, (reading_t){count, level});
        if (falling) {
            ulp_debug_led_on();
            ulp_debug_print_pulse(count);
            ulp_debug_led_off();
            wake = count % CONFIG_ULP_WAKEUP_PULSE_COUNT == 0;
        }
    }
    // Even with no gas flow, each completed sample proves the ULP is running.
    heartbeat++;
    if (wake) {
        ulp_riscv_wakeup_main_processor();
    }
    return 0;
}
