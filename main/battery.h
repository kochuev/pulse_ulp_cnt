#pragma once

#include "esp_err.h"

// Read and calculate the battery voltage using ADC and calibration
esp_err_t read_battery_voltage(float *voltage);

// Convert LiFePO4 battery voltage to percentage (0-100%)
float lifepo4_voltage_to_percent(float v);
