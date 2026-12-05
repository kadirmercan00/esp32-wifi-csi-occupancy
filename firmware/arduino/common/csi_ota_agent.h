#pragma once

/**
 * @file csi_ota_agent.h
 * @brief Local-LAN Fleet Heartbeat + Dynamic Host Discovery + HTTP Pull OTA Agent.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <HTTPUpdate.h>
#include <WiFiClient.h>
#include <esp_wifi.h>

#ifndef HOST_UDP_IP
#define HOST_UDP_IP "192.168.1.132"
#endif

#ifndef FLEET_FEEDBACK_PORT
#define FLEET_FEEDBACK_PORT 5556
#endif

#ifndef FLEET_CMD_PORT
#define FLEET_CMD_PORT 5557
#endif

#ifndef OTA_TOKEN
#define OTA_TOKEN "csi-ota-2026"
#endif

typedef void (*ota_hook_fn_t)(void);

class CsiOtaAgent {
public:
    void begin(const char *role, const char *fw_version,
               ota_hook_fn_t on_pause = nullptr,
               ota_hook_fn_t on_resume = nullptr) {
        _role = role;
        _fw_version = fw_version;
        _on_pause = on_pause;
        _on_resume = on_resume;

        if (!_host_ip.fromString(HOST_UDP_IP)) {
            _host_ip = IPAddress(255, 255, 255, 255);
        }
        _host_discovered = false;

        uint8_t mac[6] = {0};
        esp_wifi_get_mac(WIFI_IF_STA, mac);
        snprintf(_mac_str, sizeof(_mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        snprintf(_device_id, sizeof(_device_id), "CSI-%s-%02X%02X",
                 (strcmp(role, "tx") == 0) ? "TX" : "RX", mac[4], mac[5]);

        _cmd_udp.begin(FLEET_CMD_PORT);
        _last_hb_ms = 0;
        _started = true;
        Serial.printf("[OTA] Agent ready | ID=%s | FW=v%s | CmdUDP=%d | InitialHost=%s:%d\n",
                      _device_id, _fw_version, FLEET_CMD_PORT,
                      _host_ip.toString().c_str(), FLEET_FEEDBACK_PORT);
        sendHeartbeat();
    }

    const char *deviceId() const { return _device_id; }
    IPAddress hostIp() const { return _host_ip; }
    bool hasDiscoveredHost() const { return _host_discovered; }

    void poll() {
        if (!_started || WiFi.status() != WL_CONNECTED) {
            return;
        }

        unsigned long now = millis();
        if (_last_hb_ms == 0 || (now - _last_hb_ms) >= 5000) {
            _last_hb_ms = now;
            sendHeartbeat();
        }

        int pkt_len = _cmd_udp.parsePacket();
        if (pkt_len > 0) {
            IPAddress sender = _cmd_udp.remoteIP();
            char buf[512];
            int n = _cmd_udp.read(buf, sizeof(buf) - 1);
            if (n > 0) {
                buf[n] = '\0';
                Serial.printf("[OTA] UDP cmd from %s (%d bytes): %s\n",
                              sender.toString().c_str(), n, buf);
                handleCommand(String(buf), sender);
            }
        }
    }

private:
    WiFiUDP _cmd_udp;
    WiFiUDP _fb_udp;
    const char *_role = "rx";
    const char *_fw_version = "1.0.0";
    ota_hook_fn_t _on_pause = nullptr;
    ota_hook_fn_t _on_resume = nullptr;
    char _device_id[24] = {0};
    char _mac_str[20] = {0};
    IPAddress _host_ip;
    bool _host_discovered = false;
    unsigned long _last_hb_ms = 0;
    bool _started = false;

    IPAddress subnetBroadcastIp() const {
        uint32_t ip = static_cast<uint32_t>(WiFi.localIP());
        uint32_t mask = static_cast<uint32_t>(WiFi.subnetMask());
        if (mask == 0) {
            return IPAddress(255, 255, 255, 255);
        }
        return IPAddress(ip | ~mask);
    }

    void sendJson(const String &payload) {
        if (WiFi.status() != WL_CONNECTED) {
            return;
        }
        IPAddress bcast = subnetBroadcastIp();
        _fb_udp.beginPacket(bcast, FLEET_FEEDBACK_PORT);
        _fb_udp.write(reinterpret_cast<const uint8_t *>(payload.c_str()), payload.length());
        _fb_udp.endPacket();

        if (_host_discovered && _host_ip != bcast) {
            _fb_udp.beginPacket(_host_ip, FLEET_FEEDBACK_PORT);
            _fb_udp.write(reinterpret_cast<const uint8_t *>(payload.c_str()), payload.length());
            _fb_udp.endPacket();
        }
    }

    void sendHeartbeat() {
        char json[320];
        snprintf(
            json, sizeof(json),
            "{\"type\":\"heartbeat\",\"id\":\"%s\",\"role\":\"%s\",\"mac\":\"%s\","
            "\"ip\":\"%s\",\"fw\":\"%s\",\"rssi\":%d,\"ch\":%d,\"uptime_s\":%lu}",
            _device_id, _role, _mac_str,
            WiFi.localIP().toString().c_str(),
            _fw_version, WiFi.RSSI(), WiFi.channel(),
            static_cast<unsigned long>(millis() / 1000));
        sendJson(String(json));
    }

    void sendEvent(const char *event, const char *version, int code, const String &reason) {
        String safe_reason = reason;
        safe_reason.replace("\"", "'");
        safe_reason.replace("\n", " ");
        safe_reason.replace("\r", "");

        Serial.printf("[OTA] EVENT=%s | target_ver=v%s | code=%d | %s\n",
                      event, version, code, safe_reason.c_str());

        String json = "{\"type\":\"ota_feedback\",\"id\":\"";
        json += _device_id;
        json += "\",\"role\":\"";
        json += _role;
        json += "\",\"event\":\"";
        json += event;
        json += "\",\"version\":\"";
        json += version;
        json += "\",\"code\":";
        json += String(code);
        json += ",\"reason\":\"";
        json += safe_reason;
        json += "\"}";
        sendJson(json);
    }

    static String extractField(const String &json, const char *key) {
        String pattern = String("\"") + key + "\":\"";
        int idx = json.indexOf(pattern);
        if (idx < 0) return "";
        int start = idx + pattern.length();
        int end = json.indexOf('"', start);
        if (end < 0) return "";
        return json.substring(start, end);
    }

    bool matchesTarget(const String &target) const {
        if (target == "ALL") return true;
        if (target == "ALL_TX" && strcmp(_role, "tx") == 0) return true;
        if (target == "ALL_RX" && strcmp(_role, "rx") == 0) return true;
        return target.equalsIgnoreCase(_device_id) || target.equalsIgnoreCase(_mac_str);
    }

    void handleCommand(const String &json, IPAddress sender) {
        String cmd = extractField(json, "cmd");
        if (cmd == "discover") {
            if (sender != IPAddress(0, 0, 0, 0)) {
                bool changed = (!_host_discovered || _host_ip != sender);
                _host_ip = sender;
                _host_discovered = true;
                if (changed) {
                    Serial.printf("[OTA] Host discovered: %s\n", _host_ip.toString().c_str());
                }
            }
            sendHeartbeat();
            return;
        }

        if (cmd != "ota") {
            return;
        }

        String target = extractField(json, "target");
        if (!matchesTarget(target)) {
            Serial.printf("[OTA] Ignored cmd for target=%s (this=%s)\n", target.c_str(), _device_id);
            return;
        }

        if (sender != IPAddress(0, 0, 0, 0)) {
            _host_ip = sender;
            _host_discovered = true;
        }

        String token = extractField(json, "token");
        String url = extractField(json, "url");
        String version = extractField(json, "version");

        if (token != String(OTA_TOKEN)) {
            sendEvent("ota_error", version.c_str(), -401, "Invalid OTA token");
            return;
        }

        if (url.length() < 8) {
            sendEvent("ota_error", version.c_str(), -400, "Missing or invalid firmware URL");
            return;
        }

        sendEvent("ota_start", version.c_str(), 0, "Downloading " + url);
        if (_on_pause) {
            _on_pause();
        }
        delay(100);

        WiFiClient client;
        httpUpdate.rebootOnUpdate(false);
        t_httpUpdate_return ret = httpUpdate.update(client, url);

        if (ret == HTTP_UPDATE_OK) {
            sendEvent("ota_success", version.c_str(), 200, "Flash verified, rebooting");
            delay(300);
            ESP.restart();
        } else if (ret == HTTP_UPDATE_NO_UPDATES) {
            sendEvent("ota_error", version.c_str(), 304, "No update available");
        } else {
            int err_code = httpUpdate.getLastError();
            String err_str = httpUpdate.getLastErrorString();
            sendEvent("ota_error", version.c_str(), err_code, err_str);
        }

        if (_on_resume) {
            _on_resume();
        }
    }
};
