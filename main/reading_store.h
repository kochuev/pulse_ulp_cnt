#pragma once

#include "nvs_flash.h"
#include "ulp/count_slots.h"

esp_err_t restore_reading(nvs_handle_t nvs, reading_t *reading);
esp_err_t store_reading(nvs_handle_t nvs, reading_t reading);
