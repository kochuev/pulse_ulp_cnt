#include <stdbool.h>
#include "esp_attr.h"
#include "reading_store.h"

// Store the count and switch level in one NVS value. Restoring them separately
// could count a switch that stayed closed across a reset twice.
esp_err_t restore_reading(nvs_handle_t nvs, reading_t *reading)
{
    uint64_t packed;
    esp_err_t err = nvs_get_u64(nvs, "reading", &packed);
    if (err == ESP_OK) {
        if ((packed >> 32) > LEVEL_UNKNOWN) {
            return ESP_ERR_INVALID_STATE;
        }
        reading->level = packed >> 32;
        reading->count = (uint32_t)packed;
        return ESP_OK;
    }
    if (err != ESP_ERR_NVS_NOT_FOUND) {
        return err;
    }

    // Older firmware saved only the count. Let the first stable sample set the level.
    reading->level = LEVEL_UNKNOWN;
    err = nvs_get_u32(nvs, "pulse_count", &reading->count);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        // Only a missing pair of keys means a new meter. Never treat a read error as zero.
        reading->count = 0;
        return ESP_OK;
    }
    return err;
}

esp_err_t store_reading(nvs_handle_t nvs, reading_t reading)
{
    static RTC_DATA_ATTR bool commit_pending;
    uint64_t packed = ((uint64_t)reading.level << 32) | reading.count;
    uint64_t previous;
    esp_err_t err = nvs_get_u64(nvs, "reading", &previous);
    if (err == ESP_OK) {
        // After a failed commit, a matching read alone does not prove the write stuck.
        if (previous == packed && !commit_pending) {
            return ESP_OK;
        }
        if ((uint32_t)previous > reading.count || (previous >> 32) > LEVEL_UNKNOWN) {
            return ESP_ERR_INVALID_STATE;
        }
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        return err;
    }
    err = nvs_set_u64(nvs, "reading", packed);
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
        commit_pending = err != ESP_OK;
    }
    return err;
}
