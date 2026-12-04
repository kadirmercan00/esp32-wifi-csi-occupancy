/**
 * @file rx_node.ino
 * @brief Non-Blocking Wi-Fi CSI Receiver (Arduino-ESP32 / FreeRTOS)
 *
 * Captures raw 802.11 CSI in the Wi-Fi driver callback, pushes records into a
 * FreeRTOS queue, and streams CSI_DATA frames over 921600 baud UART.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>

#define CSI_WIFI_CHANNEL 11
#define CSI_MAX_BYTES    384
#define CSI_QUEUE_LEN    32

typedef struct {
    int64_t  timestamp_us;
    int8_t   rssi;
    uint8_t  channel;
    uint16_t len;
    uint8_t  mac[6];
    int8_t   buf[CSI_MAX_BYTES];
} csi_frame_t;

static QueueHandle_t s_csi_queue = nullptr;
static volatile uint32_t s_dropped_frames = 0;

static void IRAM_ATTR wifi_csi_rx_cb(void *ctx, wifi_csi_info_t *info) {
    (void)ctx;
    if (!info || !info->buf || info->len <= 0 || !s_csi_queue) {
        return;
    }

    csi_frame_t frame;
    frame.timestamp_us = esp_timer_get_time();
    frame.rssi         = info->rx_ctrl.rssi;
    frame.channel      = info->rx_ctrl.channel;
    frame.len          = (info->len > CSI_MAX_BYTES) ? CSI_MAX_BYTES : static_cast<uint16_t>(info->len);
    memcpy(frame.mac, info->mac, 6);
    memcpy(frame.buf, info->buf, frame.len);

    BaseType_t woken = pdFALSE;
    if (xQueueSendFromISR(s_csi_queue, &frame, &woken) != pdTRUE) {
        s_dropped_frames++;
    }
    if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static void promiscuous_rx_cb(void *buf, wifi_promiscuous_pkt_type_t type) {
    (void)buf;
    (void)type;
}

void setup() {
    Serial.begin(921600);
    delay(300);

    s_csi_queue = xQueueCreate(CSI_QUEUE_LEN, sizeof(csi_frame_t));
    if (!s_csi_queue) {
        Serial.println("CSI_RX_ERR,queue_create_failed");
        while (true) {
            delay(1000);
        }
    }

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    wifi_promiscuous_filter_t filt = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA
    };
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(promiscuous_rx_cb);
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(CSI_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_ps(WIFI_PS_NONE);

    wifi_csi_config_t csi_cfg = {};
    csi_cfg.lltf_en           = true;
    csi_cfg.htltf_en          = true;
    csi_cfg.stbc_htltf2_en    = true;
    csi_cfg.ltf_merge_en      = true;
    csi_cfg.channel_filter_en = true;
    csi_cfg.manu_scale        = false;
    csi_cfg.shift             = false;

    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(wifi_csi_rx_cb, nullptr));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));

    Serial.printf("CSI_RX_READY,CH=%d\n", CSI_WIFI_CHANNEL);
}

void loop() {
    static uint32_t seq = 0;
    csi_frame_t frame;

    if (xQueueReceive(s_csi_queue, &frame, pdMS_TO_TICKS(100)) == pdTRUE) {
        seq++;
        Serial.printf("CSI_DATA,%lu,%lld,%02X:%02X:%02X:%02X:%02X:%02X,%d,%u,%u,\"[",
                      static_cast<unsigned long>(seq),
                      static_cast<long long>(frame.timestamp_us),
                      frame.mac[0], frame.mac[1], frame.mac[2],
                      frame.mac[3], frame.mac[4], frame.mac[5],
                      frame.rssi,
                      frame.channel,
                      frame.len);

        for (uint16_t i = 0; i < frame.len; i++) {
            Serial.printf("%d%s", frame.buf[i], (i + 1 < frame.len) ? "," : "");
        }
        Serial.println("]\"");
    }
}
