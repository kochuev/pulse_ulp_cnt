/*
 * ULP-RISC-V pulse counter with edge detection and debounce.
 * Optional LED flash and UART debug output (controlled by ULP_DEBUG_ENABLED).
 * Wakes main CPU every 10 pulses.
 */

#include <stdint.h>
#include <stdbool.h>
#include "ulp_riscv.h"
#include "ulp_riscv_gpio.h"
#include "ulp_riscv_utils.h"
#include "soc/rtc_cntl_reg.h"
#include "sdkconfig.h"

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
#define DEBOUNCE_MS     2000  // 2s debounce

//--------------------------------------------------
// Shared variables (visible to main CPU)
//--------------------------------------------------
volatile uint32_t pulse_count = 0;
volatile uint32_t last_gpio_level = true;  // assume idle high
volatile uint32_t heartbeat = 0;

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
    heartbeat = (heartbeat + 1) & 0xFFFFFFFF;
    ulp_debug_init();

    // Configure pulse input
    ulp_riscv_gpio_init(PULSE_GPIO);
    ulp_riscv_gpio_input_enable(PULSE_GPIO);
    ulp_riscv_gpio_pullup(PULSE_GPIO);
    ulp_riscv_gpio_pulldown_disable(PULSE_GPIO);

    ulp_riscv_delay_cycles(5 * ULP_RISCV_CYCLES_PER_MS);

    bool level = ulp_riscv_gpio_get_level(PULSE_GPIO);

    if (!level && last_gpio_level) {
        // Falling edge detected
        pulse_count++;
        last_gpio_level = level;

        ulp_debug_led_on();
        ulp_debug_print_pulse(pulse_count);

        // Debounce delay
        ulp_riscv_delay_cycles(DEBOUNCE_MS * ULP_RISCV_CYCLES_PER_MS);
        ulp_debug_led_off();

        // Wake main CPU every CONFIG_ULP_WAKEUP_PULSE_COUNT pulses
        if ((pulse_count % CONFIG_ULP_WAKEUP_PULSE_COUNT) == 0) {
            #if CONFIG_ULP_DEBUG_ENABLED
            ulp_riscv_print_str("Waking main CPU\n");
            #endif
            ulp_riscv_wakeup_main_processor();
        }
    } 
    else if (level && !last_gpio_level) {
        // Rising edge detected
        last_gpio_level = level;
        ulp_riscv_delay_cycles(DEBOUNCE_MS * ULP_RISCV_CYCLES_PER_MS);
    }

    return 0; // never reached
}
