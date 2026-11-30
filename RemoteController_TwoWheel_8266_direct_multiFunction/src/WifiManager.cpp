#include "WifiManager.h"

WifiManager::WifiManager() : _apStarted(false) {}

void WifiManager::begin() {
    WiFi.mode(WIFI_AP);

    WiFi.softAPConfig(
        Settings::WIFI_IP,
        Settings::WIFI_GATEWAY,
        Settings::WIFI_SUBNET
    );

    bool ok;
    if (strlen(Settings::WIFI_PASSWORD) == 0) {
        ok = WiFi.softAP(Settings::WIFI_SSID);
    } else {
        ok = WiFi.softAP(Settings::WIFI_SSID, Settings::WIFI_PASSWORD);
    }

    if (ok) {
        _apStarted = true;
        Serial.printf("[WiFi] AP started. SSID=%s IP=%s\n",
                      Settings::WIFI_SSID,
                      WiFi.softAPIP().toString().c_str());
    } else {
        _apStarted = false;
        Serial.println("[WiFi] AP start FAILED");
    }
}

uint8_t WifiManager::getStationCount() const {
    return WiFi.softAPgetStationNum();
}
