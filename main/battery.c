#include "battery.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"

static adc_oneshot_unit_handle_t adc1_handle;
static adc_cali_handle_t adc1_cali_handle;

#define TAG "BATTERY"

// Initialize ADC and calibration for battery voltage measurement
void battery_adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc1_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_8, &chan_cfg));

    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };
    if (adc_cali_create_scheme_line_fitting(&cali_cfg, &adc1_cali_handle) != ESP_OK) {
        ESP_LOGW(TAG, "Calibration not supported, using raw ADC readings");
        adc1_cali_handle = NULL;
    }
}

// Read and calculate the battery voltage using ADC and calibration
float read_battery_voltage(void)
{
    const int SAMPLES = 10;
    const float MEASURED_DIVIDER_RATIO = 0.5f;
    const float HW_CORRECTION = 1.0f;

    int raw;
    int mv;
    int32_t sum_mv = 0;

    ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHANNEL_8, &raw));

    for (int i = 0; i < SAMPLES; ++i) {
        ESP_ERROR_CHECK(adc_oneshot_read(adc1_handle, ADC_CHANNEL_8, &raw));
        if (adc1_cali_handle) {
            ESP_ERROR_CHECK(adc_cali_raw_to_voltage(adc1_cali_handle, raw, &mv));
        } else {
            mv = raw * 3300 / 4095;
        }
        sum_mv += mv;
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    float avg_mV = (float)sum_mv / SAMPLES;
    float mid_v = avg_mV / 1000.0f;
    float corrected_mid_v = mid_v * HW_CORRECTION;
    float vbat = corrected_mid_v / MEASURED_DIVIDER_RATIO;

    ESP_LOGI(TAG, "avg_mV=%.1f, corrected_mid_v=%.3f, vbat=%.3f", avg_mV, corrected_mid_v, vbat);
    return vbat;
}

// Convert LiFePO4 battery voltage to percentage (0-100%)
float lifepo4_voltage_to_percent(float v) {
    if (v >= 3.45) return 100.0f;
    else if (v > 3.40) return 90.0f + (v - 3.40f) * 200.0f;
    else if (v > 3.35) return 70.0f + (v - 3.35f) * 400.0f;
    else if (v > 3.30) return 40.0f + (v - 3.30f) * 600.0f;
    else if (v > 3.20) return 10.0f + (v - 3.20f) * 300.0f;
    else if (v > 3.00) return (v - 3.00f) * 50.0f;
    else return 0.0f;
}
