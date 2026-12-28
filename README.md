# ESP32 433 感測總覽

ESP32 + CC1101 接收 433MHz 現成無線感測器，MQTT 上 dashboard 總覽。便宜、省電、不用每個感測器都連 Wi-Fi。

## 下載
- 最新版：https://github.com/tsengmo/esp32-433-sensor-hub/releases/latest
- 所有版本：https://github.com/tsengmo/esp32-433-sensor-hub/releases
- Release 附 SHA256SUMS.txt，PowerShell `Get-FileHash <檔案>` 比對

## 驗證狀態
規劃中，未實機驗證。韌體為骨架，dashboard 為模擬資料。

## 架構
433 感測器 → CC1101（SPI）→ ESP32 解碼 → MQTT `433hub/<device>` → dashboard

## 支援清單（規劃）
TPMS 胎壓、溫濕度、雨量、氣象站、漏水、土壤、門窗、電力計

## 授權
MIT，見 LICENSE。
