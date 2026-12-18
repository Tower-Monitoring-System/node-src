#pragma once
#include "Arduino.h"

enum wifi_mode_t { WIFI_OFF, WIFI_AP };
struct IPAddress {
  IPAddress(int, int, int, int) {}
};
namespace mock {
inline unsigned wifiStopFailures = 0, wifiStops = 0;
inline bool softApStartFails = false;
}
struct MockWiFi {
  wifi_mode_t getMode() const { return mock::wifiActive ? WIFI_AP : WIFI_OFF; }
  void persistent(bool) {}
  bool mode(wifi_mode_t mode) {
    if (mode == WIFI_OFF && mock::wifiActive) {
      ++mock::wifiStops;
      if (mock::wifiStopFailures) {
        --mock::wifiStopFailures;
        return false;
      }
      mock::adcBlockedUntil = millis() + 120;
    }
    mock::wifiActive = mode == WIFI_AP;
    return true;
  }
  bool softAPdisconnect(bool off) { return !mock::wifiStopFailures && (!off || mode(WIFI_OFF)); }
  bool softAPConfig(IPAddress, IPAddress, IPAddress) { return true; }
  bool softAP(const char*, const char*, int, bool, int) { return !mock::softApStartFails; }
};
inline MockWiFi WiFi;
