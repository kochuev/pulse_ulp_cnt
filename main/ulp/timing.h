#pragma once

// The pull-up needs time to settle before each sample. The ULP sleeps
// between samples rather than waiting for the switch to stop bouncing.
#define ULP_SLEEP_US 20000U
#define GPIO_SETTLE_US 500U
#define STABLE_SAMPLES 3U
