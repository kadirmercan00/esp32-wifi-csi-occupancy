/**
 * @file tx_node.ino
 * @brief Dedicated ESP-NOW 802.11n OFDM Wi-Fi CSI Transmitter (Arduino-ESP32)
 *
 * If local `secrets.h` is present, briefly associates with the home Wi-Fi AP
 * to auto-lock onto the exact router channel used by rx_node, then sends
 * direct 1-hop 50 Hz 802.11n OFDM (MCS0) ESP-NOW broadcast frames.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#if __has_include("secrets.h")
#include "secrets.h"
#define USE_WIFI_CHANNEL_SYNC 1
#else
#define USE_WIFI_CHANNEL_SYNC 0
#endif

#define DEFAULT_CSI_CHANNEL 11
#define CSI_TX_RATE_HZ      50
#define CSI_TX_PERIOD_MS    (1000 / CSI_TX_RATE_HZ)

static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

typedef struct __attribute__((packed)) {
    uint32_t seq;
    int64_t  timestamp_us;
} csi_tx_payload_t;

static csi_tx_payload_t g_payload = {0};
static TickType_t g_last_wake = 0;
static uint8_t g_channel = DEFAULT_CSI_CHANNEL;

static uint8_t discover_router_channel() {
#if USE_WIFI_CHANNEL_SYNC
    Serial.printf("CSI_TX_INFO,connecting_to_sync_channel=%s\n", WIFI_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASS);

    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - start) < 12000) {
        delay(200);
    }
    if (WiFi.status() == WL_CONNECTED) {
        uint8_t ch = static_cast<uint8_t>(WiFi.channel());
        Serial.printf("CSI_TX_INFO,synced_router_channel=%u\n", ch);
        WiFi.disconnect(false);
        delay(100);
        return ch;
    }
    Serial.println("CSI_TX_WARN,wifi_sync_timeout_using_default_ch11");
#endif
    return DEFAULT_CSI_CHANNEL;
}

void setup() {
    Serial.begin(921600);
    delay(300);

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    g_channel = discover_router_channel();

    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(g_channel, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);
    esp_wifi_set_ps(WIFI_PS_NONE);

    if (esp_now_init() != ESP_OK) {
        Serial.println("CSI_TX_ERR,esp_now_init_failed");
        while (true) {
            delay(1000);
        }
    }

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST_MAC, 6);
    peer.channel = g_channel;
    peer.encrypt = false;

    if (esp_now_add_peer(&peer) != ESP_OK) {
        Serial.println("CSI_TX_ERR,esp_now_add_peer_failed");
        while (true) {
            delay(1000);
        }
    }

    /* Force 802.11n OFDM (MCS0) so packets carry L-LTF/HT-LTF for CSI capture */
    esp_wifi_config_espnow_rate(WIFI_IF_STA, WIFI_PHY_RATE_MCS0_LGI);

    uint8_t mac[6] = {0};
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    Serial.printf("CSI_TX_READY,MAC=%02X:%02X:%02X:%02X:%02X:%02X,CH=%u,HZ=%d\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                  g_channel, CSI_TX_RATE_HZ);

    g_last_wake = xTaskGetTickCount();
}

void loop() {
    g_payload.seq++;
    g_payload.timestamp_us = esp_timer_get_time();
    esp_now_send(BROADCAST_MAC, reinterpret_cast<const uint8_t *>(&g_payload), sizeof(g_payload));

    if (g_payload.seq % 100 == 0) {
        uint8_t mac[6] = {0};
        esp_wifi_get_mac(WIFI_IF_STA, mac);
        Serial.printf("CSI_TX_READY,MAC=%02X:%02X:%02X:%02X:%02X:%02X,CH=%u,SEQ=%lu\n",
                      mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                      g_channel, static_cast<unsigned long>(g_payload.seq));
    }

    vTaskDelayUntil(&g_last_wake, pdMS_TO_TICKS(CSI_TX_PERIOD_MS));
}
