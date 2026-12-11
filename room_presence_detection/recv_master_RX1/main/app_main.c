/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file app_main.c
 * @brief CSI Master Receiver for Room Presence Detection
 *
 * This firmware runs on the master receiver device. It:
 * - Receives ESP-NOW packets and extracts CSI data (Link 1)
 * - Receives detection results from slave nodes (Link 2, 3)
 * - Fuses multi-link results using voting mechanism
 * - Creates WiFi AP hotspot for web access
 * - Provides HTTP server with WebSocket for real-time status
 * - Shows status via LED
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <sys/param.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"

#include "nvs_flash.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_http_server.h"
#include "esp_event.h"

#include "led_strip.h"
#include "esp_radar.h"
#include "../../presence_link.h"
#include "../../presence_radio.h"

static const char *TAG = "recv_master";

/* Embedded web files */
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[] asm("_binary_index_html_end");
extern const uint8_t style_css_start[] asm("_binary_style_css_start");
extern const uint8_t style_css_end[] asm("_binary_style_css_end");
extern const uint8_t app_js_start[] asm("_binary_app_js_start");
extern const uint8_t app_js_end[] asm("_binary_app_js_end");

/* Configuration */
#define CONFIG_AP_SSID                  "RoomSensor"
#define CONFIG_AP_PASSWORD              "12345678"
#define CONFIG_AP_MAX_CONN              4
#define RADAR_BUFF_MAX_LEN              25
#define MAX_SLAVE_NODES                 2
#define STATUS_JSON_SIZE                768
#define LINK_TIMEOUT_MS                 3000  /* Consider link dead after 3s */

/* Sender's MAC address - used for CSI filtering */
static const uint8_t CONFIG_CSI_SEND_MAC[] = {0x1a, 0x00, 0x00, 0x00, 0x00, 0x00};

/* LED GPIO */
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
static httpd_handle_t g_httpd = NULL;
static SemaphoreHandle_t g_state_mutex = NULL;
static esp_radar_handle_t g_radar_peer = NULL;

/* Per-link status and sensitivity */
typedef struct {
    bool active;
    bool room_status;
    bool human_status;
    float wander;           /* Raw value from sensor */
    float jitter;           /* Raw value from sensor */
    int8_t rssi;
    uint32_t last_update;
    
    /* Per-link sensitivity (independently adjustable) */
    bool settings_known;
    presence_values_t sensitivity;
} link_status_t;

/* Global detection state */
typedef struct {
    /* Local detection buffers (Link 0) */
    float wander_buff[RADAR_BUFF_MAX_LEN];
    float jitter_buff[RADAR_BUFF_MAX_LEN];
    uint32_t buff_count;
    
    /* Local thresholds from empty-room calibration */
    presence_values_t thresholds;
    
    /* Per-link status */
    link_status_t links[3];  /* 0=local, 1=slave1, 2=slave2 */
    
    /* Fused result */
    bool room_status;        /* >=2 links detect presence/motion -> has person */
    bool human_status;       /* >=2 links detect motion -> moving; else stationary */
    
    /* Calibration */
    bool calibrating;
    uint32_t calibration_start_time;
    uint32_t calibration_duration_ms;
    uint32_t calibration_first_sample;
    float calibration_jitter_floor;
} master_state_t;

static master_state_t g_state = {
    .buff_count = 0,
    .room_status = false,
    .human_status = false,
    .calibrating = false,
    .calibration_start_time = 0,
    .calibration_duration_ms = 30000,
    .links = {
        { .settings_known = true, .sensitivity = { 0.15f, 0.20f } },
    },
};

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#define ESP_IF_WIFI_STA ESP_MAC_WIFI_STA
#endif

/* Utility functions */
static float trimmean(const float *array, size_t len, float percent)
{
    if (len == 0) return 0.0f;
    float *sorted = malloc(len * sizeof(float));
    if (!sorted) return 0.0f;
    memcpy(sorted, array, len * sizeof(float));
    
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

static float median(const float *array, size_t len)
{
    if (len == 0) return 0.0f;
    float *sorted = malloc(len * sizeof(float));
    if (!sorted) return 0.0f;
    memcpy(sorted, array, len * sizeof(float));
    
    for (size_t i = 0; i < len - 1; i++) {
        for (size_t j = 0; j < len - i - 1; j++) {
            if (sorted[j] > sorted[j + 1]) {
                float temp = sorted[j];
                sorted[j] = sorted[j + 1];
                sorted[j + 1] = temp;
            }
        }
    }
    
    float result = (len % 2 == 0) ? 
        (sorted[len/2 - 1] + sorted[len/2]) / 2.0f : sorted[len/2];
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

    presence_values_t sensitivity = g_state.links[0].sensitivity;
    presence_load_values(handle, "sensitivity", "link0_w_sens", "link0_j_sens", &sensitivity);
    if (presence_valid_sensitivity(sensitivity)) {
        g_state.links[0].sensitivity = sensitivity;
    }
    presence_load_values(handle, "thresholds", "wander_th", "jitter_th", &g_state.thresholds);
    nvs_close(handle);

    ESP_LOGI(TAG, "Settings loaded: wander_th=%.6f, jitter_th=%.6f",
             g_state.thresholds.wander, g_state.thresholds.jitter);
}

/* LED functions */
static esp_err_t led_init(void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = WS2812_GPIO,
        .max_leds = 1,
    };
    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .flags = { .with_dma = false }
    };
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &g_led_strip));
    led_strip_clear(g_led_strip);
    return ESP_OK;
}

static void led_update(bool room, bool moving, bool calibrating)
{
    if (!g_led_strip) return;
    
    if (calibrating) {
        static bool blink = false;
        led_strip_set_pixel(g_led_strip, 0, blink ? 255 : 0, blink ? 255 : 0, 0);
        blink = !blink;
    } else if (room) {
        if (moving) {
            led_strip_set_pixel(g_led_strip, 0, 0, 255, 0);  /* Green = moving */
        } else {
            led_strip_set_pixel(g_led_strip, 0, 255, 255, 255);  /* White = present */
        }
    } else {
        led_strip_set_pixel(g_led_strip, 0, 0, 0, 0);  /* Off = empty */
    }
    led_strip_refresh(g_led_strip);
}

/* The caller holds the state mutex. */
static void fuse_detection_results(uint32_t now)
{
    int detection_count = 0;
    int motion_count = 0;
    int active_count = 0;

    for (int i = 0; i <= MAX_SLAVE_NODES; i++) {
        link_status_t *link = &g_state.links[i];
        link->active = link->active && now - link->last_update < LINK_TIMEOUT_MS;
        if (!link->active || g_state.calibrating) {
            link->room_status = false;
            link->human_status = false;
            continue;
        }
        if (i == 0) {
            link->room_status = presence_above_threshold(link->wander, link->sensitivity.wander,
                                                         g_state.thresholds.wander);
            link->human_status = presence_above_threshold(link->jitter, link->sensitivity.jitter,
                                                          g_state.thresholds.jitter);
        }

        active_count++;
        detection_count += link->room_status || link->human_status;
        motion_count += link->human_status;
    }

    int min_detection = active_count >= 2 ? 2 : 1;
    g_state.room_status = detection_count >= min_detection;
    g_state.human_status = motion_count >= min_detection;
}

/**
 * @brief WiFi radar callback for local CSI processing (Link 1)
 */
static void wifi_radar_cb(void *ctx, const wifi_radar_info_t *info)
{
    if (!isfinite(info->waveform_wander) || !isfinite(info->waveform_jitter)) {
        return;
    }
    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    g_state.wander_buff[g_state.buff_count % RADAR_BUFF_MAX_LEN] = info->waveform_wander;
    g_state.jitter_buff[g_state.buff_count % RADAR_BUFF_MAX_LEN] = info->waveform_jitter;
    g_state.buff_count++;

    size_t sample_count = MIN(g_state.buff_count, RADAR_BUFF_MAX_LEN);
    if (sample_count < 5) {
        xSemaphoreGive(g_state_mutex);
        return;
    }

    float wander_avg = trimmean(g_state.wander_buff, sample_count, 0.5f);
    float jitter_med = median(g_state.jitter_buff, sample_count);

    if (g_state.calibrating && g_state.buff_count - g_state.calibration_first_sample >= RADAR_BUFF_MAX_LEN) {
        g_state.calibration_jitter_floor = fmaxf(g_state.calibration_jitter_floor, jitter_med);
    }
    g_state.links[0].active = true;
    g_state.links[0].wander = wander_avg;
    g_state.links[0].jitter = jitter_med;
    g_state.links[0].last_update = esp_log_timestamp();
    xSemaphoreGive(g_state_mutex);
}

static void wifi_radar_cb_ex(void *ctx, const uint8_t mac[6], const wifi_radar_info_t *info)
{
    (void)mac;
    wifi_radar_cb(ctx, info);
}

/**
 * @brief ESP-NOW receive callback - handle reports from slaves
 */
static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len)
{
    (void)recv_info;
    if (len < sizeof(presence_report_t)) {
        return;
    }

    presence_report_t report;
    memcpy(&report, data, sizeof(report));
    if (report.msg_type != PRESENCE_REPORT || report.node_id == 0 ||
        report.node_id > MAX_SLAVE_NODES || !isfinite(report.wander) || !isfinite(report.jitter)) {
        return;
    }

    presence_values_t sensitivity;
    bool settings_known = false;
    if (len == sizeof(presence_settings_report_t)) {
        memcpy(&sensitivity, data + sizeof(report), sizeof(sensitivity));
        settings_known = presence_valid_sensitivity(sensitivity);
    }

    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    link_status_t *link = &g_state.links[report.node_id];
    link->active = true;
    link->room_status = report.room_status != 0;
    link->human_status = report.human_status != 0;
    link->wander = report.wander;
    link->jitter = report.jitter;
    link->last_update = esp_log_timestamp();
    link->settings_known = settings_known;
    if (settings_known) {
        link->sensitivity = sensitivity;
    }
    xSemaphoreGive(g_state_mutex);
}

static const uint8_t broadcast_addr[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

static esp_err_t broadcast_calibration_cmd(uint8_t cmd)
{
    return esp_now_send(broadcast_addr, &cmd, sizeof(cmd));
}

/* HTTP Handlers */
static esp_err_t http_get_index(httpd_req_t *req)
{
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, (const char *)index_html_start, 
                    index_html_end - index_html_start);
    return ESP_OK;
}

static esp_err_t http_get_style(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/css");
    httpd_resp_send(req, (const char *)style_css_start,
                    style_css_end - style_css_start);
    return ESP_OK;
}

static esp_err_t http_get_script(httpd_req_t *req)
{
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    httpd_resp_set_type(req, "application/javascript");
    httpd_resp_send(req, (const char *)app_js_start,
                    app_js_end - app_js_start);
    return ESP_OK;
}

static int format_status(char buf[STATUS_JSON_SIZE])
{
    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    uint32_t now = esp_log_timestamp();
    fuse_detection_results(now);

    uint32_t remaining = 0;
    uint32_t elapsed = now - g_state.calibration_start_time;
    if (g_state.calibrating && elapsed < g_state.calibration_duration_ms) {
        remaining = (g_state.calibration_duration_ms - elapsed + 999) / 1000;
    }

    int len = snprintf(buf, STATUS_JSON_SIZE,
        "{\"room\":%d,\"moving\":%d,\"calibrating\":%d,\"calib_remaining\":%lu,"
        "\"wander_th\":%.6g,\"jitter_th\":%.6g,\"links\":[",
        g_state.room_status, g_state.human_status, g_state.calibrating, (unsigned long)remaining,
        g_state.thresholds.wander, g_state.thresholds.jitter);

    for (int i = 0; i <= MAX_SLAVE_NODES; i++) {
        const link_status_t *link = &g_state.links[i];
        char wander_sens[16] = "null";
        char jitter_sens[16] = "null";
        if (link->settings_known && link->active) {
            snprintf(wander_sens, sizeof(wander_sens), "%.3f", link->sensitivity.wander);
            snprintf(jitter_sens, sizeof(jitter_sens), "%.3f", link->sensitivity.jitter);
        }

        len += snprintf(buf + len, STATUS_JSON_SIZE - len,
            "%s{\"active\":%d,\"room\":%d,\"move\":%d,\"wander\":%.6g,\"jitter\":%.6g,"
            "\"w_sens\":%s,\"j_sens\":%s}",
            i == 0 ? "" : ",", link->active, link->room_status, link->human_status,
            link->wander, link->jitter, wander_sens, jitter_sens);
    }
    xSemaphoreGive(g_state_mutex);

    memcpy(buf + len, "]}", 3);
    return len + 2;
}

static esp_err_t http_get_status(httpd_req_t *req)
{
    char buf[STATUS_JSON_SIZE];
    int len = format_status(buf);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, len);
}

/* Serialize manual and automatic calibration transitions with the state mutex. */
static esp_err_t finish_calibration(bool timed)
{
    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    uint32_t elapsed = esp_log_timestamp() - g_state.calibration_start_time;
    if (!g_state.calibrating || (timed && elapsed < g_state.calibration_duration_ms)) {
        xSemaphoreGive(g_state_mutex);
        return ESP_OK;
    }

    presence_values_t thresholds;
    esp_err_t err = esp_radar_train_stop_ex(g_radar_peer, &thresholds.wander, &thresholds.jitter);
    if (err == ESP_OK) {
        /* Use the largest smoothed idle reading as a floor for the motion threshold. */
        thresholds.jitter = fmaxf(thresholds.jitter, g_state.calibration_jitter_floor);
        if (presence_valid_thresholds(thresholds)) {
            g_state.thresholds = thresholds;
        } else {
            err = ESP_ERR_INVALID_STATE;
        }
    }
    g_state.calibrating = false;
    xSemaphoreGive(g_state_mutex);

    esp_err_t send_err = broadcast_calibration_cmd(PRESENCE_CALIBRATE_STOP);
    if (send_err != ESP_OK) {
        ESP_LOGW(TAG, "Could not send calibration stop: %s", esp_err_to_name(send_err));
    }
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Calibration done: wander_th=%.6f, jitter_th=%.6f",
                 thresholds.wander, thresholds.jitter);
        err = presence_save_values("thresholds", thresholds);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Calibration failed: %s", esp_err_to_name(err));
    }
    return err == ESP_OK ? send_err : err;
}

static esp_err_t http_post_calibrate(httpd_req_t *req)
{
    char buf[16];
    if (req->content_len == 0 || req->content_len >= sizeof(buf)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid action");
    }
    int ret = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (ret <= 0) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing action");
    }
    buf[ret] = '\0';

    if (strcmp(buf, "start") == 0) {
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        esp_err_t err = ESP_OK;
        if (!g_state.calibrating) {
            err = esp_radar_train_start_ex(g_radar_peer);
            if (err == ESP_OK) {
                err = broadcast_calibration_cmd(PRESENCE_CALIBRATE_START);
                if (err == ESP_OK) {
                    g_state.calibrating = true;
                    g_state.calibration_start_time = esp_log_timestamp();
                    g_state.calibration_first_sample = g_state.buff_count;
                    g_state.calibration_jitter_floor = 0.0f;
                } else {
                    esp_radar_train_stop_ex(g_radar_peer, NULL, NULL);
                }
            }
        }
        xSemaphoreGive(g_state_mutex);
        if (err != ESP_OK) {
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not start calibration");
        }

        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"status\":\"calibrating\",\"duration\":30}");
    }
    if (strcmp(buf, "stop") == 0) {
        if (finish_calibration(false) != ESP_OK) {
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not complete calibration");
        }
        httpd_resp_set_type(req, "application/json");
        return httpd_resp_sendstr(req, "{\"status\":\"done\"}");
    }
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid action");
}

static float read_json_number(const char *body, const char *key)
{
    const char *value = strstr(body, key);
    if (value == NULL) {
        return NAN;
    }
    value += strlen(key);
    value += strspn(value, " \t\r\n");
    if (*value++ != ':') {
        return NAN;
    }
    char *end;
    float number = strtof(value, &end);
    if (end == value) {
        return NAN;
    }
    end += strspn(end, " \t\r\n");
    return (*end == ',' || *end == '}') ? number : NAN;
}

static bool slave_has_settings(int index, presence_values_t desired)
{
    xSemaphoreTake(g_state_mutex, portMAX_DELAY);
    const link_status_t *link = &g_state.links[index];
    bool applied = link->active && esp_log_timestamp() - link->last_update < LINK_TIMEOUT_MS &&
                   link->settings_known && link->sensitivity.wander == desired.wander &&
                   link->sensitivity.jitter == desired.jitter;
    xSemaphoreGive(g_state_mutex);
    return applied;
}

static bool apply_slave_sensitivity(int index, presence_values_t settings)
{
    presence_sensitivity_command_t command = {
        .command = PRESENCE_SET_SENSITIVITY,
        .node_id = index,
        .sensitivity = settings,
    };

    for (int attempt = 0; attempt < 3; attempt++) {
        if (slave_has_settings(index, settings)) {
            return true;
        }
        esp_err_t err = esp_now_send(broadcast_addr, (const uint8_t *)&command, sizeof(command));
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Could not send settings to node %d: %s", index, esp_err_to_name(err));
        }
        for (int wait = 0; wait < 3; wait++) {
            vTaskDelay(pdMS_TO_TICKS(100));
            if (slave_has_settings(index, settings)) {
                return true;
            }
        }
    }
    return false;
}

static esp_err_t http_post_sensitivity(httpd_req_t *req)
{
    char buf[256];
    size_t remaining = req->content_len;
    if (remaining == 0 || remaining >= sizeof(buf)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid request body");
    }

    char *body = buf;
    while (remaining > 0) {
        int received = httpd_req_recv(req, body, remaining);
        if (received <= 0) {
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Incomplete request body");
        }
        body += received;
        remaining -= received;
    }
    *body = '\0';

    float link = read_json_number(buf, "\"link\"");
    presence_values_t settings = {
        .wander = read_json_number(buf, "\"wander_sens\""),
        .jitter = read_json_number(buf, "\"jitter_sens\""),
    };
    if (!(link >= 0 && link <= MAX_SLAVE_NODES && link == (int)link) ||
        !presence_valid_sensitivity(settings)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid link or sensitivity");
    }

    int index = (int)link;
    if (index == 0) {
        if (presence_save_values("sensitivity", settings) != ESP_OK) {
            return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Could not save settings");
        }
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        g_state.links[0].sensitivity = settings;
        xSemaphoreGive(g_state_mutex);
    } else {
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        const link_status_t *receiver = &g_state.links[index];
        bool online = receiver->active && esp_log_timestamp() - receiver->last_update < LINK_TIMEOUT_MS;
        bool settings_known = receiver->settings_known;
        xSemaphoreGive(g_state_mutex);

        if (!online) {
            httpd_resp_set_status(req, "503 Service Unavailable");
            return httpd_resp_sendstr(req, "Receiver is offline. Try again when it is online.");
        }
        if (!settings_known) {
            httpd_resp_set_status(req, "409 Conflict");
            return httpd_resp_sendstr(req, "Update this receiver's firmware to apply sensitivity settings.");
        }
        if (!apply_slave_sensitivity(index, settings)) {
            httpd_resp_set_status(req, "503 Service Unavailable");
            return httpd_resp_sendstr(req, "Receiver did not confirm settings. Try again.");
        }
    }

    char resp[128];
    snprintf(resp, sizeof(resp), "{\"link\":%d,\"wander_sens\":%.3f,\"jitter_sens\":%.3f}",
             index, settings.wander, settings.jitter);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, resp);
}

/* WebSocket client management */
#define MAX_WS_CLIENTS 4
static int g_ws_clients[MAX_WS_CLIENTS] = {-1, -1, -1, -1};
static SemaphoreHandle_t g_ws_mutex = NULL;

static void ws_add_client(int fd)
{
    xSemaphoreTake(g_ws_mutex, portMAX_DELAY);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (g_ws_clients[i] < 0) {
            g_ws_clients[i] = fd;
            ESP_LOGI(TAG, "WebSocket client added: fd=%d, slot=%d", fd, i);
            break;
        }
    }
    xSemaphoreGive(g_ws_mutex);
}

static void ws_remove_client(int fd)
{
    xSemaphoreTake(g_ws_mutex, portMAX_DELAY);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        if (g_ws_clients[i] == fd) {
            g_ws_clients[i] = -1;
            ESP_LOGI(TAG, "WebSocket client removed: fd=%d", fd);
            break;
        }
    }
    xSemaphoreGive(g_ws_mutex);
}

/* Async send work structure */
typedef struct {
    httpd_handle_t hd;
    int fd;
    char data[STATUS_JSON_SIZE];
    size_t len;
} ws_async_arg_t;

static void ws_async_send(void *arg)
{
    ws_async_arg_t *a = (ws_async_arg_t *)arg;
    
    httpd_ws_frame_t ws_pkt = {
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)a->data,
        .len = a->len,
        .final = true,
    };
    
    esp_err_t ret = httpd_ws_send_frame_async(a->hd, a->fd, &ws_pkt);
    if (ret != ESP_OK) {
        ESP_LOGD(TAG, "WS send failed fd=%d: %s", a->fd, esp_err_to_name(ret));
        ws_remove_client(a->fd);
    }
    
    free(arg);
}

static void ws_broadcast(const char *data, size_t len)
{
    if (!g_httpd || !g_ws_mutex) return;
    
    xSemaphoreTake(g_ws_mutex, portMAX_DELAY);
    for (int i = 0; i < MAX_WS_CLIENTS; i++) {
        int fd = g_ws_clients[i];
        if (fd >= 0) {
            ws_async_arg_t *arg = malloc(sizeof(ws_async_arg_t));
            if (arg) {
                arg->hd = g_httpd;
                arg->fd = fd;
                memcpy(arg->data, data, len);
                arg->len = len;
                
                if (httpd_queue_work(g_httpd, ws_async_send, arg) != ESP_OK) {
                    free(arg);
                }
            }
        }
    }
    xSemaphoreGive(g_ws_mutex);
}

/* WebSocket handler */
static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        int fd = httpd_req_to_sockfd(req);
        ws_add_client(fd);
        ESP_LOGI(TAG, "WebSocket handshake, fd=%d", fd);
        return ESP_OK;
    }
    
    /* Handle incoming WebSocket messages */
    httpd_ws_frame_t ws_pkt;
    memset(&ws_pkt, 0, sizeof(ws_pkt));
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;
    
    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK) {
        int fd = httpd_req_to_sockfd(req);
        ws_remove_client(fd);
        return ret;
    }
    
    return ESP_OK;
}

/**
 * @brief WebSocket status broadcast task - runs at 4Hz
 */
static void ws_broadcast_task(void *arg)
{
    char buf[STATUS_JSON_SIZE];
    ESP_LOGI(TAG, "WebSocket broadcast task started");

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(250));
        finish_calibration(true);
        int len = format_status(buf);
        ws_broadcast(buf, len);

        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        bool room = g_state.room_status;
        bool moving = g_state.human_status;
        bool calibrating = g_state.calibrating;
        xSemaphoreGive(g_state_mutex);
        led_update(room, moving, calibrating);
    }
}

/**
 * @brief Start HTTP server
 */
static httpd_handle_t start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 10;
    config.stack_size = 8192;
    
    if (httpd_start(&g_httpd, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server");
        return NULL;
    }
    
    /* Register URI handlers */
    httpd_uri_t uri_index = { .uri = "/", .method = HTTP_GET, .handler = http_get_index };
    httpd_uri_t uri_style = { .uri = "/style.css", .method = HTTP_GET, .handler = http_get_style };
    httpd_uri_t uri_script = { .uri = "/app.js", .method = HTTP_GET, .handler = http_get_script };
    httpd_uri_t uri_status = { .uri = "/api/status", .method = HTTP_GET, .handler = http_get_status };
    httpd_uri_t uri_calibrate = { .uri = "/api/calibrate", .method = HTTP_POST, .handler = http_post_calibrate };
    httpd_uri_t uri_sensitivity = { .uri = "/api/sensitivity", .method = HTTP_POST, .handler = http_post_sensitivity };
    httpd_uri_t uri_ws = { .uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .is_websocket = true };
    
    httpd_register_uri_handler(g_httpd, &uri_index);
    httpd_register_uri_handler(g_httpd, &uri_style);
    httpd_register_uri_handler(g_httpd, &uri_script);
    httpd_register_uri_handler(g_httpd, &uri_status);
    httpd_register_uri_handler(g_httpd, &uri_calibrate);
    httpd_register_uri_handler(g_httpd, &uri_sensitivity);
    httpd_register_uri_handler(g_httpd, &uri_ws);
    
    ESP_LOGI(TAG, "HTTP server started");
    return g_httpd;
}

/**
 * @brief Initialize WiFi AP mode
 */
static void wifi_ap_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    
    esp_netif_create_default_wifi_ap();
    
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    
    /* Configure AP + STA mode for both AP hotspot and CSI reception */
    wifi_config_t ap_config = {
        .ap = {
            .ssid = CONFIG_AP_SSID,
            .password = CONFIG_AP_PASSWORD,
            .ssid_len = strlen(CONFIG_AP_SSID),
            .channel = PRESENCE_WIFI_CHANNEL,
            .max_connection = CONFIG_AP_MAX_CONN,
            .authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_config));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_start());
    
    /* Use the same 20 MHz channel for dashboard clients and sensing traffic. */
#if CONFIG_IDF_TARGET_ESP32C5
    ESP_ERROR_CHECK(esp_wifi_set_band_mode(WIFI_BAND_MODE_2G_ONLY));
#endif
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_AP, PRESENCE_WIFI_BANDWIDTH));
    ESP_ERROR_CHECK(esp_wifi_set_bandwidth(WIFI_IF_STA, PRESENCE_WIFI_BANDWIDTH));
    ESP_ERROR_CHECK(esp_wifi_set_channel(PRESENCE_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    
    /* Set fixed MAC for sender identification */
    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    ESP_LOGI(TAG, "STA MAC: " MACSTR, MAC2STR(mac));
    
    esp_netif_ip_info_t ip_info;
    esp_netif_get_ip_info(esp_netif_get_handle_from_ifkey("WIFI_AP_DEF"), &ip_info);
    ESP_LOGI(TAG, "AP IP: " IPSTR, IP2STR(&ip_info.ip));
}

/**
 * @brief Initialize radar CSI reception
 */
static void radar_init(void)
{
    /* CSI configuration */
    esp_radar_csi_config_t csi_config = ESP_RADAR_CSI_CONFIG_DEFAULT();
    memcpy(csi_config.filter_mac, CONFIG_CSI_SEND_MAC, 6);
    csi_config.csi_recv_interval = 10;
    
    /* Decoder configuration */
    esp_radar_dec_config_t dec_config = ESP_RADAR_DEC_CONFIG_DEFAULT();
    dec_config.wifi_radar_cb_ex = wifi_radar_cb_ex;
    dec_config.wifi_radar_cb_ex_ctx = NULL;
    
    /* Initialize subsystems (WiFi already initialized in AP mode) */
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_radar_csi_init(&csi_config));
    
    /* Initialize ESP-NOW */
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_set_pmk((uint8_t *)"pmk1234567890123"));
    
    /* Add broadcast peer */
    esp_now_peer_info_t peer = {
        .channel = PRESENCE_WIFI_CHANNEL,
        .ifidx = WIFI_IF_STA,
        .encrypt = false,
        .peer_addr = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff},
    };
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    
    /* Register receive callback */
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));
    
    ESP_ERROR_CHECK(esp_radar_dec_init(&dec_config));
    ESP_ERROR_CHECK(esp_radar_new_peer(CONFIG_CSI_SEND_MAC, &g_radar_peer));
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
    
    /* Load saved settings from NVS */
    nvs_load_settings();
    
    /* Initialize mutexes */
    g_state_mutex = xSemaphoreCreateMutex();
    g_ws_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(g_state_mutex && g_ws_mutex ? ESP_OK : ESP_ERR_NO_MEM);
    
    /* Initialize LED */
    led_init();
    
    ESP_LOGI(TAG, "================ RECV MASTER ================");
    ESP_LOGI(TAG, "AP SSID: %s, Password: %s", CONFIG_AP_SSID, CONFIG_AP_PASSWORD);
    ESP_LOGI(TAG, "Web interface: http://192.168.4.1");
    
    /* Initialize WiFi AP */
    wifi_ap_init();
    
    /* Initialize radar */
    radar_init();
    
    /* Start radar processing */
    ESP_ERROR_CHECK(esp_radar_start());
    
    /* Start HTTP server */
    start_webserver();
    
    /* Start WebSocket broadcast task */
    xTaskCreate(ws_broadcast_task, "ws_broadcast", 4096, NULL, 5, NULL);
    
    ESP_LOGI(TAG, "Master receiver started");
    ESP_LOGI(TAG, "Connect to WiFi '%s' and open http://192.168.4.1", CONFIG_AP_SSID);
    
    /* Main loop - periodic status logging */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        
        char buf[STATUS_JSON_SIZE];
        format_status(buf);
        ESP_LOGD(TAG, "Status: %s", buf);
    }
}
