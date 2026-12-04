/**
 * @file tx_main.c
 * @brief Dedicated ESP-NOW Wi-Fi CSI Packet Transmitter (ESP32-WROOM-32)
 *
 * Transmits fixed-rate ESP-NOW broadcast frames at a deterministic interval
 * using FreeRTOS vTaskDelayUntil so the paired RX node captures clean CSI.
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_now.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#define TAG                     "CSI_TX"
#define CSI_WIFI_CHANNEL        11
#define CSI_TX_RATE_HZ          50
#define CSI_TX_PERIOD_MS        (1000 / CSI_TX_RATE_HZ)

static const uint8_t BROADCAST_MAC[ESP_NOW_ETH_ALEN] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

typedef struct __attribute__((packed)) {
    uint32_t seq;
    int64_t  timestamp_us;
} csi_tx_payload_t;

static void wifi_init_espnow(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(CSI_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));

    /* Disable power save for deterministic radio timing */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    ESP_ERROR_CHECK(esp_now_init());

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, BROADCAST_MAC, ESP_NOW_ETH_ALEN);
    peer.channel = CSI_WIFI_CHANNEL;
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));

    uint8_t own_mac[6] = {0};
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, own_mac));
    ESP_LOGI(TAG, "ESP-NOW TX initialized | MAC=%02X:%02X:%02X:%02X:%02X:%02X | CH=%d | %d Hz",
             own_mac[0], own_mac[1], own_mac[2], own_mac[3], own_mac[4], own_mac[5],
             CSI_WIFI_CHANNEL, CSI_TX_RATE_HZ);
}

static void tx_task(void *pvParameters)
{
    (void)pvParameters;
    csi_tx_payload_t payload = {0};
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        payload.seq++;
        payload.timestamp_us = esp_timer_get_time();

        esp_err_t err = esp_now_send(BROADCAST_MAC, (const uint8_t *)&payload, sizeof(payload));
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "esp_now_send failed: %s", esp_err_to_name(err));
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CSI_TX_PERIOD_MS));
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_init_espnow();
    xTaskCreatePinnedToCore(tx_task, "csi_tx_task", 4096, NULL, 5, NULL, 1);
}
