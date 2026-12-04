/**
 * @file rx_main.c
 * @brief Non-Blocking Wi-Fi CSI Receiver Node (ESP32-WROOM-32)
 *
 * Captures raw 802.11 CSI frames inside the Wi-Fi driver callback, pushes
 * compact records into a FreeRTOS queue, and streams formatted CSI frames
 * over high-speed UART (921600 baud) from a dedicated writer task.
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#define TAG                 "CSI_RX"
#define CSI_WIFI_CHANNEL    11
#define CSI_MAX_BYTES       384
#define CSI_QUEUE_LEN       32

typedef struct {
    int64_t  timestamp_us;
    int8_t   rssi;
    uint8_t  channel;
    uint16_t len;
    uint8_t  mac[6];
    int8_t   buf[CSI_MAX_BYTES];
} csi_frame_t;

static QueueHandle_t s_csi_queue = NULL;
static uint32_t s_dropped_frames = 0;

/* Keep Wi-Fi CSI callback minimal and non-blocking */
static void wifi_csi_rx_cb(void *ctx, wifi_csi_info_t *info)
{
    (void)ctx;
    if (!info || !info->buf || info->len <= 0 || !s_csi_queue) {
        return;
    }

    csi_frame_t frame;
    frame.timestamp_us = esp_timer_get_time();
    frame.rssi         = info->rx_ctrl.rssi;
    frame.channel      = info->rx_ctrl.channel;
    frame.len          = (info->len > CSI_MAX_BYTES) ? CSI_MAX_BYTES : (uint16_t)info->len;
    memcpy(frame.mac, info->mac, 6);
    memcpy(frame.buf, info->buf, frame.len);

    if (xQueueSend(s_csi_queue, &frame, 0) != pdTRUE) {
        s_dropped_frames++;
    }
}

static void uart_writer_task(void *pvParameters)
{
    (void)pvParameters;
    csi_frame_t frame;
    uint32_t seq = 0;

    while (1) {
        if (xQueueReceive(s_csi_queue, &frame, portMAX_DELAY) == pdTRUE) {
            seq++;
            printf("CSI_DATA,%lu,%lld,%02X:%02X:%02X:%02X:%02X:%02X,%d,%u,%u,\"[",
                   (unsigned long)seq,
                   (long long)frame.timestamp_us,
                   frame.mac[0], frame.mac[1], frame.mac[2],
                   frame.mac[3], frame.mac[4], frame.mac[5],
                   frame.rssi,
                   frame.channel,
                   frame.len);

            for (uint16_t i = 0; i < frame.len; i++) {
                printf("%d%s", frame.buf[i], (i + 1 < frame.len) ? "," : "");
            }
            printf("]\"\n");
        }
    }
}

static void wifi_init_csi_rx(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(CSI_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));

    wifi_csi_config_t csi_cfg = {
        .lltf_en           = true,
        .htltf_en          = true,
        .stbc_htltf2_en    = true,
        .ltf_merge_en      = true,
        .channel_filter_en = true,
        .manu_scale        = false,
        .shift             = false,
    };

    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(wifi_csi_rx_cb, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));

    ESP_LOGI(TAG, "Wi-Fi CSI RX listening on channel %d", CSI_WIFI_CHANNEL);
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    s_csi_queue = xQueueCreate(CSI_QUEUE_LEN, sizeof(csi_frame_t));
    configASSERT(s_csi_queue != NULL);

    xTaskCreatePinnedToCore(uart_writer_task, "csi_uart_task", 4096, NULL, 5, NULL, 1);
    wifi_init_csi_rx();
}
