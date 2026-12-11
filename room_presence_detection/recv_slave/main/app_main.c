/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file app_main.c
 * @brief CSI Slave Receiver for Room Presence Detection
 *
 * This firmware runs on slave receiver devices. It:
 * - Receives ESP-NOW packets and extracts CSI data
 * - Calculates presence/movement indicators using esp-radar
 * - Sends detection results to the master node via ESP-NOW
 * - Shows status via LED
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "nvs_flash.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"

#include "led_strip.h"
#include "esp_radar.h"
#include "../../presence_link.h"
#include "../../presence_radio.h"

static const char *TAG = "recv_slave";

/* Configuration */
#define RADAR_BUFF_MAX_LEN              25
#define CALIBRATION_TIMEOUT_MS          31000

/* Sender's MAC address - used for CSI filtering */
static const uint8_t CONFIG_CSI_SEND_MAC[] = {0x1a, 0x00, 0x00, 0x00, 0x00, 0x00};

/* Master receiver's MAC address - set during pairing or use broadcast */
static uint8_t g_master_mac[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

/* LED GPIO - different for different boards */
#if CONFIG_IDF_TARGET_ESP32C5
#define WS2812_GPIO 27
#elif CONFIG_IDF_TARGET_ESP32C6 || CONFIG_IDF_TARGET_ESP32C61
#define WS2812_GPIO 8
#elif CONFIG_IDF_TARGET_ESP32S3
#define WS2812_GPIO 38
#elif CONFIG_IDF_TARGET_ESP32C3
#define WS2812_GPIO 8
#else
#define WS2812_GPIO 4
#endif

static led_strip_handle_t g_led_strip = NULL;
static esp_radar_handle_t g_radar_peer = NULL;
static SemaphoreHandle_t g_settings_mutex;
static QueueHandle_t g_command_queue;

typedef struct {
    uint8_t command;
    presence_values_t values;
} receiver_command_t;

/* Detection state */
typedef struct {
    float wander_buff[RADAR_BUFF_MAX_LEN];
    float jitter_buff[RADAR_BUFF_MAX_LEN];
    uint32_t buff_count;
    presence_values_t thresholds;
    presence_values_t sensitivity;
    bool calibrating;
    uint32_t calibration_start;
    uint32_t calibration_first_sample;
    float calibration_jitter_floor;
} detection_state_t;

static detection_state_t g_detect = {
    .sensitivity = { 0.15f, 0.20f },
};

/* Build with CONFIG_SLAVE_NODE_ID=1 for RX2 or =2 for RX3. */
#ifdef CONFIG_SLAVE_NODE_ID
static const uint8_t g_node_id = CONFIG_SLAVE_NODE_ID;
#else
static uint8_t g_node_id = 2;
#endif

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#define ESP_IF_WIFI_STA ESP_MAC_WIFI_STA
#endif

/**
 * @brief Calculate trimmed mean (remove outliers)
 */
static float trimmean(const float *array, size_t len, float percent)
{
    if (len == 0) return 0.0f;
    
    /* Simple implementation: sort and trim edges */
    float *sorted = malloc(len * sizeof(float));
    if (!sorted) return 0.0f;
    
    memcpy(sorted, array, len * sizeof(float));
    
    /* Bubble sort (small array, acceptable) */
    for (size_t i = 0; i < len - 1; i++) {
        for (size_t j = 0; j < len - i - 1; j++) {
            if (sorted[j] > sorted[j + 1]) {
                float temp = sorted[j];
                sorted[j] = sorted[j + 1];
                sorted[j + 1] = temp;
            }
        }
    }
    
    size_t trim = (size_t)(len * percent / 2);
    float sum = 0;
    size_t count = 0;
    
    for (size_t i = trim; i < len - trim; i++) {
        sum += sorted[i];
        count++;
    }
    
    free(sorted);
    return count > 0 ? sum / count : 0.0f;
}

/**
 * @brief Calculate median
 */
static float median(const float *array, size_t len)
{
    if (len == 0) return 0.0f;
    
    float *sorted = malloc(len * sizeof(float));
    if (!sorted) return 0.0f;
    
    memcpy(sorted, array, len * sizeof(float));
    
    /* Bubble sort */
    for (size_t i = 0; i < len - 1; i++) {
        for (size_t j = 0; j < len - i - 1; j++) {
            if (sorted[j] > sorted[j + 1]) {
                float temp = sorted[j];
                sorted[j] = sorted[j + 1];
                sorted[j + 1] = temp;
            }
        }
    }
    
    float result;
    if (len % 2 == 0) {
        result = (sorted[len / 2 - 1] + sorted[len / 2]) / 2.0f;
    } else {
        result = sorted[len / 2];
    }
    
    free(sorted);
    return result;
}

static void nvs_load_settings(void)
{
    nvs_handle_t handle;
    if (nvs_open("presence", NVS_READONLY, &handle) != ESP_OK) {
        ESP_LOGI(TAG, "No saved settings found, using defaults");
        return;
    }

    presence_values_t sensitivity = g_detect.sensitivity;
    presence_load_values(handle, "sensitivity", "wander_sens", "jitter_sens", &sensitivity);
    if (presence_valid_sensitivity(sensitivity)) {
        g_detect.sensitivity = sensitivity;
    }
    presence_load_values(handle, "thresholds", "wander_th", "jitter_th", &g_detect.thresholds);
    nvs_close(handle);
}

/**
 * @brief Initialize LED strip
 */
static esp_err_t led_init(void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = WS2812_GPIO,
        .max_leds = 1,
    };
    
    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .flags = {
            .with_dma = false,
        }
    };
    
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &g_led_strip));
    led_strip_clear(g_led_strip);
    
    return ESP_OK;
}

/**
 * @brief Update LED based on detection status
 */
static void led_update_status(bool room_status, bool human_status, bool calibrating)
{
    if (!g_led_strip) return;
    
    if (calibrating) {
        /* Yellow blink during calibration */
        static bool blink = false;
        if (blink) {
            led_strip_set_pixel(g_led_strip, 0, 255, 255, 0);
        } else {
            led_strip_set_pixel(g_led_strip, 0, 0, 0, 0);
        }
        blink = !blink;
    } else if (room_status || human_status) {
        if (human_status) {
            /* Green = someone moving */
            led_strip_set_pixel(g_led_strip, 0, 0, 255, 0);
        } else {
            /* White = someone present but still */
            led_strip_set_pixel(g_led_strip, 0, 255, 255, 255);
        }
    } else {
        /* Off = no one */
        led_strip_set_pixel(g_led_strip, 0, 0, 0, 0);
    }
    
    led_strip_refresh(g_led_strip);
}

/**
 * @brief Send detection result to master
 */
static void send_result_to_master(float wander, float jitter, bool room, bool motion,
                                  presence_values_t sensitivity, uint32_t now)
{
    presence_settings_report_t report = {
        .status = {
            .msg_type = PRESENCE_REPORT,
            .node_id = g_node_id,
            .room_status = room,
            .human_status = motion,
            .wander = wander,
            .jitter = jitter,
            .timestamp = now,
        },
        .sensitivity = sensitivity,
    };

    esp_err_t ret = esp_now_send(g_master_mac, (const uint8_t *)&report, sizeof(report));
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Failed to send report to master: %s", esp_err_to_name(ret));
    }
}

/**
 * @brief WiFi radar callback - called when radar data is available
 */
static void wifi_radar_cb(void *ctx, const wifi_radar_info_t *info)
{
    static uint32_t last_send_time;
    if (!isfinite(info->waveform_wander) || !isfinite(info->waveform_jitter)) {
        return;
    }

    xSemaphoreTake(g_settings_mutex, portMAX_DELAY);
    g_detect.wander_buff[g_detect.buff_count % RADAR_BUFF_MAX_LEN] = info->waveform_wander;
    g_detect.jitter_buff[g_detect.buff_count % RADAR_BUFF_MAX_LEN] = info->waveform_jitter;
    g_detect.buff_count++;

    size_t sample_count = g_detect.buff_count < RADAR_BUFF_MAX_LEN ?
                          g_detect.buff_count : RADAR_BUFF_MAX_LEN;
    uint32_t now = esp_log_timestamp();
    if (sample_count < 5 || now - last_send_time < 100) {
        xSemaphoreGive(g_settings_mutex);
        return;
    }
    last_send_time = now;

    float wander = trimmean(g_detect.wander_buff, sample_count, 0.5f);
    float jitter = median(g_detect.jitter_buff, sample_count);

    presence_values_t sensitivity = g_detect.sensitivity;
    presence_values_t thresholds = g_detect.thresholds;
    bool calibrating = g_detect.calibrating;
    if (calibrating && g_detect.buff_count - g_detect.calibration_first_sample >= RADAR_BUFF_MAX_LEN) {
        g_detect.calibration_jitter_floor = fmaxf(g_detect.calibration_jitter_floor, jitter);
    }
    xSemaphoreGive(g_settings_mutex);

    bool room = !calibrating && presence_above_threshold(wander, sensitivity.wander, thresholds.wander);
    bool motion = !calibrating && presence_above_threshold(jitter, sensitivity.jitter, thresholds.jitter);

    led_update_status(room, motion, calibrating);
    send_result_to_master(wander, jitter, room, motion, sensitivity, now);
    ESP_LOGD(TAG, "Room: %d, Moving: %d, Wander: %.6f, Jitter: %.6f", room, motion, wander, jitter);
}

static void wifi_radar_cb_ex(void *ctx, const uint8_t mac[6], const wifi_radar_info_t *info)
{
    (void)mac;
    wifi_radar_cb(ctx, info);
}

/**
 * @brief ESP-NOW receive callback - handle commands from master
 */
static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len)
{
    /* TX packets carry a counter whose low byte can match a command. */
    if (len < 1 || memcmp(recv_info->src_addr, CONFIG_CSI_SEND_MAC, sizeof(CONFIG_CSI_SEND_MAC)) == 0) {
        return;
    }

    receiver_command_t command = { .command = data[0] };
    switch (command.command) {
        case PRESENCE_CALIBRATE_START:
        case PRESENCE_CALIBRATE_STOP:
            if (len != 1) {
                return;
            }
            break;
        case PRESENCE_SET_THRESHOLDS:
            if (len != 1 + sizeof(command.values)) {
                return;
            }
            memcpy(&command.values, data + 1, sizeof(command.values));
            if (!presence_valid_thresholds(command.values)) {
                return;
            }
            break;
        case PRESENCE_SET_SENSITIVITY:
            if (len != sizeof(presence_sensitivity_command_t) || data[1] != g_node_id) {
                return;
            }
            memcpy(&command.values, data + 2, sizeof(command.values));
            if (!presence_valid_sensitivity(command.values)) {
                return;
            }
            break;
        default:
            return;
    }

    /* Keep flash writes and radar training out of the Wi-Fi task. */
    if (xQueueSend(g_command_queue, &command, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Receiver command queue full");
    }
}

static void stop_calibration(void)
{
    if (!g_detect.calibrating) {
        return;
    }

    presence_values_t thresholds;
    esp_err_t err = esp_radar_train_stop_ex(g_radar_peer, &thresholds.wander, &thresholds.jitter);
    if (err == ESP_OK) {
        xSemaphoreTake(g_settings_mutex, portMAX_DELAY);
        thresholds.jitter = fmaxf(thresholds.jitter, g_detect.calibration_jitter_floor);
        xSemaphoreGive(g_settings_mutex);
        err = presence_valid_thresholds(thresholds) ? presence_save_values("thresholds", thresholds)
                                                     : ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(g_settings_mutex, portMAX_DELAY);
    if (err == ESP_OK) {
        g_detect.thresholds = thresholds;
    }
    g_detect.calibrating = false;
    xSemaphoreGive(g_settings_mutex);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Calibration complete: wander_th=%.6f, jitter_th=%.6f",
                 thresholds.wander, thresholds.jitter);
    } else {
        ESP_LOGW(TAG, "Calibration failed: %s", esp_err_to_name(err));
    }
}

static void handle_receiver_command(receiver_command_t command)
{
    switch (command.command) {
        case PRESENCE_CALIBRATE_START:
            if (!g_detect.calibrating) {
                esp_err_t err = esp_radar_train_start_ex(g_radar_peer);
                if (err != ESP_OK) {
                    ESP_LOGW(TAG, "Could not start calibration: %s", esp_err_to_name(err));
                    return;
                }
                xSemaphoreTake(g_settings_mutex, portMAX_DELAY);
                g_detect.calibrating = true;
                g_detect.calibration_start = esp_log_timestamp();
                g_detect.calibration_first_sample = g_detect.buff_count;
                g_detect.calibration_jitter_floor = 0.0f;
                xSemaphoreGive(g_settings_mutex);
                ESP_LOGI(TAG, "Starting calibration");
            }
            break;
        case PRESENCE_CALIBRATE_STOP:
            stop_calibration();
            break;
        case PRESENCE_SET_THRESHOLDS:
            xSemaphoreTake(g_settings_mutex, portMAX_DELAY);
            g_detect.thresholds = command.values;
            xSemaphoreGive(g_settings_mutex);
            break;
        case PRESENCE_SET_SENSITIVITY:
            if (command.values.wander == g_detect.sensitivity.wander &&
                command.values.jitter == g_detect.sensitivity.jitter) {
                return;
            }
            esp_err_t err = presence_save_values("sensitivity", command.values);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "Could not save sensitivity: %s", esp_err_to_name(err));
                return;
            }

            xSemaphoreTake(g_settings_mutex, portMAX_DELAY);
            g_detect.sensitivity = command.values;
            xSemaphoreGive(g_settings_mutex);
            ESP_LOGI(TAG, "Sensitivity updated: wander=%.3f, jitter=%.3f",
                     command.values.wander, command.values.jitter);
            break;
    }
}

/**
 * @brief Initialize WiFi and ESP-NOW
 */
static void wifi_radar_init(void)
{
    /* WiFi configuration */
    esp_radar_wifi_config_t wifi_config = ESP_RADAR_WIFI_CONFIG_DEFAULT();
    wifi_config.channel = PRESENCE_WIFI_CHANNEL;
    wifi_config.bandwidths.ghz_2g = PRESENCE_WIFI_BANDWIDTH;
    wifi_config.second_chan = WIFI_SECOND_CHAN_NONE;
    
    /* CSI configuration */
    esp_radar_csi_config_t csi_config = ESP_RADAR_CSI_CONFIG_DEFAULT();
    memcpy(csi_config.filter_mac, CONFIG_CSI_SEND_MAC, 6);
    csi_config.csi_recv_interval = 10;  /* 100Hz */
    
    /* ESP-NOW configuration */
    esp_radar_espnow_config_t espnow_config = ESP_RADAR_ESPNOW_CONFIG_DEFAULT();
    
    /* Decoder configuration with radar callback */
    esp_radar_dec_config_t dec_config = ESP_RADAR_DEC_CONFIG_DEFAULT();
    dec_config.wifi_radar_cb_ex = wifi_radar_cb_ex;
    dec_config.wifi_radar_cb_ex_ctx = NULL;
    
    /* Initialize radar subsystems */
    ESP_ERROR_CHECK(esp_radar_wifi_init(&wifi_config));
    ESP_ERROR_CHECK(esp_radar_csi_init(&csi_config));
    ESP_ERROR_CHECK(esp_radar_espnow_init(&espnow_config));
    ESP_ERROR_CHECK(esp_radar_dec_init(&dec_config));
    ESP_ERROR_CHECK(esp_radar_new_peer(CONFIG_CSI_SEND_MAC, &g_radar_peer));
    
    /* Add master as ESP-NOW peer for sending reports */
    esp_now_peer_info_t peer = {
        .channel = PRESENCE_WIFI_CHANNEL,
        .ifidx = WIFI_IF_STA,
        .encrypt = false,
    };
    memcpy(peer.peer_addr, g_master_mac, 6);
    
    esp_err_t ret = esp_now_add_peer(&peer);
    if (ret != ESP_OK && ret != ESP_ERR_ESPNOW_EXIST) {
        ESP_LOGE(TAG, "Failed to add master peer: %s", esp_err_to_name(ret));
    }
    
    /* Register receive callback */
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
}

void app_main(void)
{
    /* Initialize NVS */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    
    /* Load saved calibration and sensitivity settings */
    nvs_load_settings();
    
    g_settings_mutex = xSemaphoreCreateMutex();
    g_command_queue = xQueueCreate(8, sizeof(receiver_command_t));
    ESP_ERROR_CHECK(g_settings_mutex && g_command_queue ? ESP_OK : ESP_ERR_NO_MEM);

    /* Initialize LED */
    led_init();
    
#ifndef CONFIG_SLAVE_NODE_ID
    /* Use the stored node ID when the build does not specify one. */
    nvs_handle_t nvs;
    if (nvs_open("config", NVS_READONLY, &nvs) == ESP_OK) {
        uint8_t saved_node_id;
        if (nvs_get_u8(nvs, "node_id", &saved_node_id) == ESP_OK &&
                (saved_node_id == 1 || saved_node_id == 2)) {
            g_node_id = saved_node_id;
        }
        nvs_close(nvs);
    }
#endif
    
    ESP_LOGI(TAG, "================ RECV SLAVE ================");
    ESP_LOGI(TAG, "Node ID: %d", g_node_id);
    ESP_LOGI(TAG, "Sender MAC filter: " MACSTR, MAC2STR(CONFIG_CSI_SEND_MAC));
    ESP_LOGI(TAG, "Thresholds: wander=%.6f, jitter=%.6f", 
             g_detect.thresholds.wander, g_detect.thresholds.jitter);
    ESP_LOGI(TAG, "Sensitivity: wander=%.3f, jitter=%.3f",
             g_detect.sensitivity.wander, g_detect.sensitivity.jitter);
    
    /* Initialize WiFi radar */
    wifi_radar_init();
    
    /* Start radar processing */
    ESP_ERROR_CHECK(esp_radar_start());
    
    ESP_LOGI(TAG, "Slave receiver started, waiting for CSI data...");
    
    while (1) {
        receiver_command_t command;
        if (xQueueReceive(g_command_queue, &command, pdMS_TO_TICKS(250)) == pdTRUE) {
            handle_receiver_command(command);
        }
        if (g_detect.calibrating &&
            esp_log_timestamp() - g_detect.calibration_start >= CALIBRATION_TIMEOUT_MS) {
            stop_calibration();
        }
    }
}
