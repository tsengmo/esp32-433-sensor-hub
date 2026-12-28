// ESP32 433 Sensor Hub 骨架（未實機驗證）
// CC1101 SPI: SCK=18 MISO=19 MOSI=23 CS=5 GDO0=4（TODO 依實際接線調整）
#include <WiFi.h>
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
// MQTT topic: 433hub/<device>
void setup() { Serial.begin(115200); /* TODO: CC1101 init, WiFi, MQTT */ }
void loop() { /* TODO: 收 433 封包、解碼、publish */ }
