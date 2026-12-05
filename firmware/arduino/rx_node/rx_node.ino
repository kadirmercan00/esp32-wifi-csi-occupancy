/**
 * @file rx_node.ino
 * @brief Non-Blocking Wi-Fi CSI Receiver (Wireless UDP + Local LAN OTA Agent)
 *
 * Captures raw 802.11n OFDM CSI in the Wi-Fi driver callback, queues records
 * via FreeRTOS, streams CSI_DATA over UDP:5555, sends 5s heartbeats to :5556,
 * and supports instant local HTTP Pull OTA via UDP:5557 with live feedback.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>

#if __has_include("secrets.h")
#include "secrets.h"
#define USE_UDP_STREAM 1
#else
#define USE_UDP_STREAM 0
#define FILTER_TX_MAC_ENABLED 0
#endif

#include "csi_ota_agent.h"

#define FW_VERSION          "1.3.0"
#define DEFAULT_CSI_CHANNEL 11
#define CSI_MAX_BYTES       384
#define CSI_QUEUE_LEN       24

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
static CsiOtaAgent g_ota;
static uint8_t g_own_mac[6] = {0};
static uint8_t g_ap_bssid[6] = {0};
static bool g_has_ap_bssid = false;

#if USE_UDP_STREAM
static WiFiUDP g_udp;
static bool g_udp_ready = false;
#endif

static void IRAM_ATTR wifi_csi_rx_cb(void *ctx, wifi_csi_info_t *info) {
    (void)ctx;
    if (!info || !info->buf || info->len <= 0 || !s_csi_queue) {
        return;
    }

    /* Auto-ignore own MAC and home router BSSID (prevents UDP feedback loop
     * while accepting ANY TX ESP32 without hardcoding its MAC!) */
    if (memcmp(info->mac, g_own_mac, 6) == 0) {
        return;
    }
    if (g_has_ap_bssid && memcmp(info->mac, g_ap_bssid, 6) == 0) {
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

static void pause_csi_for_ota() {
    esp_wifi_set_csi(false);
    esp_wifi_set_promiscuous(false);
}

static void resume_csi_after_ota() {
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_csi(true);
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
    esp_wifi_get_mac(WIFI_IF_STA, g_own_mac);

#if USE_UDP_STREAM
    Serial.printf("CSI_RX_INFO,connecting_wifi=%s\n", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - start) < 15000) {
        delay(250);
    }
    if (WiFi.status() == WL_CONNECTED) {
        g_udp_ready = true;
        uint8_t *bssid = WiFi.BSSID();
        if (bssid) {
            memcpy(g_ap_bssid, bssid, 6);
            g_has_ap_bssid = true;
        }
        g_ota.begin("rx", FW_VERSION, pause_csi_for_ota, resume_csi_after_ota);
        Serial.printf("CSI_RX_UDP_READY,ID=%s,FW=%s,IP=%s,CH=%d,TARGET=%s:%d\n",
                      g_ota.deviceId(), FW_VERSION,
                      WiFi.localIP().toString().c_str(),
                      WiFi.channel(),
                      g_ota.hostIp().toString().c_str(),
                      HOST_UDP_PORT);
    } else {
        Serial.println("CSI_RX_WARN,wifi_failed_falling_back_to_serial");
        WiFi.disconnect();
        esp_wifi_set_channel(DEFAULT_CSI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    }
#else
    WiFi.disconnect();
    esp_wifi_set_channel(DEFAULT_CSI_CHANNEL, WIFI_SECOND_CHAN_NONE);
#endif

    wifi_promiscuous_filter_t filt = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA
    };
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(promiscuous_rx_cb);
    esp_wifi_set_promiscuous(true);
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

    Serial.printf("CSI_RX_READY,ID=%s,FW=%s,CH=%d,UDP=%d\n",
                  g_ota.deviceId(), FW_VERSION, WiFi.channel(), USE_UDP_STREAM);
}

void loop() {
    g_ota.poll();

    static uint32_t seq = 0;
    static char line_buf[1400];
    csi_frame_t frame;

    if (xQueueReceive(s_csi_queue, &frame, pdMS_TO_TICKS(20)) == pdTRUE) {
        seq++;
        int pos = snprintf(
            line_buf, sizeof(line_buf),
            "CSI_DATA,%lu,%lld,%02X:%02X:%02X:%02X:%02X:%02X,%d,%u,%u,\"[",
            static_cast<unsigned long>(seq),
            static_cast<long long>(frame.timestamp_us),
            frame.mac[0], frame.mac[1], frame.mac[2],
            frame.mac[3], frame.mac[4], frame.mac[5],
            frame.rssi,
            frame.channel,
            frame.len);

        for (uint16_t i = 0; i < frame.len && pos < static_cast<int>(sizeof(line_buf) - 10); i++) {
            pos += snprintf(line_buf + pos, sizeof(line_buf) - pos,
                            "%d%s", frame.buf[i], (i + 1 < frame.len) ? "," : "");
        }
        pos += snprintf(line_buf + pos, sizeof(line_buf) - pos, "]\"\n");

#if USE_UDP_STREAM
        if (g_udp_ready && WiFi.status() == WL_CONNECTED) {
            g_udp.beginPacket(g_ota.hostIp(), HOST_UDP_PORT);
            g_udp.write(reinterpret_cast<const uint8_t *>(line_buf), pos);
            g_udp.endPacket();
            return;
        }
#endif
        Serial.write(reinterpret_cast<const uint8_t *>(line_buf), pos);
    }
}
