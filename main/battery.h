#pragma once

// Initialize ADC and calibration for battery voltage measurement
void battery_adc_init(void);

// Read and calculate the battery voltage using ADC and calibration
float read_battery_voltage(void);

// Convert LiFePO4 battery voltage to percentage (0-100%)
float lifepo4_voltage_to_percent(float v);
