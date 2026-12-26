#include "battery.h"
#include "esp_check.h"
#include "esp_rom_sys.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"

#define TAG "BATTERY"

esp_err_t read_battery_voltage(float *voltage)
{
    adc_oneshot_unit_handle_t adc1_handle;
    adc_cali_handle_t adc1_cali_handle = NULL;
    esp_err_t ret = ESP_OK;
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&unit_cfg, &adc1_handle), TAG, "ADC initialization");

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };
    ESP_GOTO_ON_ERROR(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_8, &chan_cfg), done, TAG, "ADC channel");

    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };
    ESP_GOTO_ON_ERROR(adc_cali_create_scheme_line_fitting(&cali_cfg, &adc1_cali_handle), done, TAG, "ADC calibration");
    const int SAMPLES = 10;
    const float MEASURED_DIVIDER_RATIO = 0.5f;

    int raw;
    int mv;
    int32_t sum_mv = 0;

    ESP_GOTO_ON_ERROR(adc_oneshot_read(adc1_handle, ADC_CHANNEL_8, &raw), done, TAG, "ADC warmup");

    for (int i = 0; i < SAMPLES; ++i) {
        esp_rom_delay_us(500);
        ESP_GOTO_ON_ERROR(adc_oneshot_read(adc1_handle, ADC_CHANNEL_8, &raw), done, TAG, "ADC read");
        ESP_GOTO_ON_ERROR(adc_cali_raw_to_voltage(adc1_cali_handle, raw, &mv), done, TAG, "ADC conversion");
        sum_mv += mv;
    }

    *voltage = sum_mv / (1000.0f * SAMPLES * MEASURED_DIVIDER_RATIO);
done:
    if (adc1_cali_handle) {
        adc_cali_delete_scheme_line_fitting(adc1_cali_handle);
    }
    adc_oneshot_del_unit(adc1_handle);
    return ret;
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
