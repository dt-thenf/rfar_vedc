#pragma once

#if __has_include("NetworkConfig.local.h")
#include "NetworkConfig.local.h"
#else
#include "NetworkConfig.example.h"
#endif

namespace HelmetNetwork {
constexpr bool wifiConfigured() { return WiFiSsid[0] != '\0'; }

constexpr bool mqttConfigured() {
  return wifiConfigured() && MqttHost[0] != '\0' && MqttTopic[0] != '\0';
}

constexpr bool httpsConfigured() {
  return wifiConfigured() && HttpsUrlPrefix[0] != '\0';
}
}
