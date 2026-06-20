#pragma once

// Copy this file to secrets.h and edit the values before compiling.

static constexpr const char* WIFI_SSID = "your-wifi-ssid";
static constexpr const char* WIFI_PASSWORD = "your-wifi-password";

// Optional: uncomment and adjust to skip DHCP and speed up WiFi connect time.
// Use an address outside your router's DHCP pool or reserve it in the router.
// #define WIFI_STATIC_LOCAL_IP "192.168.1.50"
// #define WIFI_STATIC_GATEWAY "192.168.1.1"
// #define WIFI_STATIC_SUBNET "255.255.255.0"
// #define WIFI_STATIC_DNS1 "192.168.1.1"
// #define WIFI_STATIC_DNS2 "1.1.1.1"

static constexpr const char* MQTT_HOST = "192.168.1.10";
static constexpr uint16_t MQTT_PORT = 1883;
static constexpr const char* MQTT_USER = "mqtt-user";
static constexpr const char* MQTT_PASSWORD = "mqtt-password";
