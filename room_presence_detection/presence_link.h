#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "nvs.h"

#define PRESENCE_REPORT 0x01
#define PRESENCE_CALIBRATE_START 0x10
#define PRESENCE_CALIBRATE_STOP 0x11
#define PRESENCE_SET_THRESHOLDS 0x12
#define PRESENCE_SET_SENSITIVITY 0x13

typedef struct {
    float wander;
    float jitter;
} presence_values_t;

/* Keep the original report prefix so mixed firmware versions can show link status. */
typedef struct __attribute__((packed)) {
    uint8_t msg_type;
    uint8_t node_id;
    uint8_t room_status;
    uint8_t human_status;
    float wander;
    float jitter;
    int8_t rssi;
    uint32_t timestamp;
} presence_report_t;

typedef struct __attribute__((packed)) {
    presence_report_t status;
    presence_values_t sensitivity;
} presence_settings_report_t;

typedef struct __attribute__((packed)) {
    uint8_t command;
    uint8_t node_id;
    presence_values_t sensitivity;
} presence_sensitivity_command_t;

static inline bool presence_valid_sensitivity(presence_values_t settings)
{
    return settings.wander >= 0.0f && settings.wander <= 5.0f &&
           settings.jitter >= 0.0f && settings.jitter <= 5.0f;
}

static inline bool presence_valid_thresholds(presence_values_t thresholds)
{
    return isfinite(thresholds.wander) && thresholds.wander > 0.0f &&
           isfinite(thresholds.jitter) && thresholds.jitter > 0.0f;
}

static inline void presence_load_values(nvs_handle_t handle, const char *key,
                                        const char *legacy_wander, const char *legacy_jitter,
                                        presence_values_t *values)
{
    size_t size = sizeof(*values);
    if (nvs_get_blob(handle, key, values, &size) == ESP_OK && size == sizeof(*values)) {
        return;
    }
    size = sizeof(values->wander);
    nvs_get_blob(handle, legacy_wander, &values->wander, &size);
    size = sizeof(values->jitter);
    nvs_get_blob(handle, legacy_jitter, &values->jitter, &size);
}

static inline esp_err_t presence_save_values(const char *key, presence_values_t values)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open("presence", NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(handle, key, &values, sizeof(values));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static inline bool presence_above_threshold(float sample, float sensitivity, float threshold)
{
    return isfinite(threshold) && threshold > 0.0f && sample * sensitivity > threshold;
}
