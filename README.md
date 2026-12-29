# ESP32 433 感測總覽

ESP32 + CC1101 接收 433MHz 現成無線感測器（溫濕度、門窗、漏水…），
解碼後 MQTT 上 dashboard 總覽。便宜、省電、不用每個感測器都連 Wi-Fi，
感測器用市售子機（電池可用數月到數年）即可。

> **硬體未製作，目前為示範數據。** ESP32 + CC1101 實機尚未製作／驗證，
> dashboard 預設顯示的裝置卡片與數值皆為模擬示範，非真實量測；
> 關閉示範數據（模擬）後才會連線 MQTT 等待真實 hub 上報。

## 線上儀表板
- https://tsengmo.github.io/esp32-433-sensor-hub/ （自動轉到 `dashboard/`；硬體未製作，預設示範數據並明確標示）

## 下載
- 目前尚無 Release，也沒有 APK / EXE；韌體與 dashboard 原始碼都在本 repo。
- 之後若發布 Release，會附 SHA256SUMS.txt 供 PowerShell `Get-FileHash <檔案>` 比對。

## 驗證狀態（誠實版）

- **韌體：完整撰寫，未實機驗證。** CC1101 暫存器初始化（433.92MHz
  OOK 非同步接收）、GDO0 中斷脈衝擷取、Nexus 溫濕度與 EV1527
  解碼器、未知協定原始脈衝上報、WiFiManager 配網、MQTT 發布與
  2 秒去重都已寫完，但尚未在實體 ESP32 + CC1101 + 感測器上跑過。
  AGC 門檻、脈衝容差、EV1527 開/關 code 對應都需實機校準。
- **Dashboard：硬體未製作，目前為示範數據**（模擬模式預設開啟，頁面頂部有明確標示，含裝置卡片、歷史折線圖、
  深淺色、響應式版面）；真實 MQTT 模式已寫（WebSocket 連
  broker.emqx.io 訂閱 `433hub/#`），尚未接實機 hub 驗證。
- 硬體清單為 2026-12-28 台灣電商查詢，型號/價格標示待確認處
  尚未核實，見 [docs/hardware-taiwan.md](docs/hardware-taiwan.md)。

## 架構

```
433 感測器 ──OOK──▶ CC1101 (SPI, GDO0 脈衝) ──▶ ESP32 解碼
                                                    │
                                          MQTT 433hub/<type>/<id> (JSON)
                                                    ▼
                                          broker.emqx.io
                                                    │
                              dashboard (MQTT over WebSocket, 單檔 HTML)
```

- MQTT topic：`433hub/<type>/<id>`，例 `433hub/thermo/3F`、
  `433hub/ev1527/A1B2C`；hub 狀態 `433hub/hub/<hubId>/status`（LWT）。
- Payload JSON 含感測值 + `hub` / `rssi` / `ts`，
  例 `{"temp_c":26.4,"humidity":61,"channel":1,"battery_ok":true,
  "hub":"A1B2C3","rssi":-67,"ts":1766920000}`。
- 配網：WiFiManager AP「433Hub-Setup」；長按 BOOT 3 秒清除重配。
  原始碼內 Wi-Fi 只放 `YOUR_WIFI_SSID` / `YOUR_WIFI_PASSWORD` 佔位符。

## 支援清單

### 已寫（韌體解碼器，未實機驗證）
- Nexus 類溫濕度子機（36 bit PWM，含通道/電池狀態）
- EV1527 門窗 / 漏水 / 遙控（24 bit，上報 address + data code，
  開/關對應待實機觸發確認）
- 未知協定原始脈衝上報（`433hub/unknown/<hash>`，供離線分析新增解碼器）

### 規劃中
- TPMS 胎壓（多為 FSK + Manchester，與 OOK 接收互斥，
  需第二顆 CC1101 或分時切換，韌體已留介面 stub）
- 雨量、氣象站（風速/風向）、土壤濕度、電力計
- EV1527 裝置學習模式（address → 名稱/類型、data → 狀態對應表）

## 文件

- [docs/hardware-taiwan.md](docs/hardware-taiwan.md) — 台灣可買硬體與價格（2026-12-28 查）
- [docs/wiring.md](docs/wiring.md) — ESP32 ↔ CC1101 接線表與文字圖
- [docs/protocol-notes.md](docs/protocol-notes.md) — OOK 編碼、rtl_433 參考、TPMS FSK 注意、新增解碼器步驟
- [docs/plan.md](docs/plan.md) — 原始規劃與里程碑

## 使用方式

1. 依 wiring.md 接線（CC1101 供電 3.3V，GDO0 → GPIO27）。
2. Arduino IDE 開 `firmware/esp32_433_hub.ino`，安裝函式庫
   WiFiManager、PubSubClient，選 ESP32 開發板燒錄。
3. 連 AP「433Hub-Setup」配網（或改本機副本的佔位符寫死，
   勿 commit 真實密碼）。
4. 瀏覽器開線上儀表板 https://tsengmo.github.io/esp32-433-sensor-hub/ 或本機 `dashboard/index.html`（預設為示範數據，頁面頂部有「硬體未製作，目前為示範數據」標示），關閉示範數據（模擬）即連真實 broker。

## 授權
MIT，見 LICENSE。
