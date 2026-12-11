#pragma once

#include "esp_idf_version.h"
#include "esp_wifi.h"

/* Keep CSI and ESP-NOW on the bandwidth used when a client joins the RX1 AP. */
#define PRESENCE_WIFI_CHANNEL 11
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
#define PRESENCE_WIFI_BANDWIDTH WIFI_BW20
#else
#define PRESENCE_WIFI_BANDWIDTH WIFI_BW_HT20
#endif
#define PRESENCE_ESPNOW_PHY_MODE WIFI_PHY_MODE_HT20
