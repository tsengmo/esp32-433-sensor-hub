# 接線說明

ESP32（傳統 ESP32-WROOM 開發板）+ CC1101 模組，SPI + GDO0 中斷。
韌體腳位定義在 `firmware/esp32_433_hub.ino` 開頭 `PIN_*`，改接線就改那裡。

## 接線表

| CC1101 模組腳位 | ESP32 GPIO | 說明 |
|---|---|---|
| VCC | 3.3V | **不可接 5V**，CC1101 供電範圍 1.8–3.6V |
| GND | GND | 共地 |
| SCK | GPIO18 | SPI clock（VSPI 預設） |
| MISO（SO / GDO1） | GPIO19 | SPI data out |
| MOSI（SI） | GPIO23 | SPI data in |
| CSN（CS） | GPIO5 | SPI chip select，韌體手動控制 |
| GDO0 | GPIO27 | 非同步串列資料輸出，CHANGE 中斷擷取脈衝 |
| GDO2 | 不接（或 GPIO26） | 韌體設定為 Carrier Sense，保留偵錯/未來 RSSI 觸發用，不接不影響接收 |
| ANT | 天線 | 433MHz 彈簧/鞭狀天線，勿空接長時間通電（本專案只收不發，空接主要影響收訊距離） |

其他：BOOT 鍵為開發板板載（GPIO0），長按 3 秒清除配網重啟；
板載 LED（GPIO2）收到並上報封包時閃一下。

## 文字接線圖

```
        ESP32 開發板                      CC1101 模組
   ┌──────────────────┐              ┌──────────────────┐
   │              3.3V ├──────────────┤ VCC              │
   │               GND ├──────────────┤ GND              │
   │            GPIO18 ├──────────────┤ SCK              │
   │            GPIO19 ├──────────────┤ MISO (SO)        │
   │            GPIO23 ├──────────────┤ MOSI (SI)        │
   │             GPIO5 ├──────────────┤ CSN              │
   │            GPIO27 ├──────────────┤ GDO0  (資料輸出)  │
   │            GPIO26 ┄┄┄┄┄┄┄┄┄┄┄┄┄┄┤ GDO2  (選接)      │
   │                   │              │ ANT ──╮ 433MHz   │
   │   BOOT(GPIO0) 板載 │              │       ╰─ 天線    │
   │   LED (GPIO2) 板載 │              └──────────────────┘
   └──────────────────┘
```

## ESP32-C3 SuperMini 注意

硬體清單中的 ESP32-C3 SuperMini（NT$90）腳位與傳統 ESP32 不同，
且 **沒有 GPIO27**。要用 C3 需改韌體 `PIN_*`，例如（待實機驗證）：

| 訊號 | 傳統 ESP32（預設） | ESP32-C3 SuperMini（建議，待驗證） |
|---|---|---|
| SCK | GPIO18 | GPIO4 |
| MISO | GPIO19 | GPIO5 |
| MOSI | GPIO23 | GPIO6 |
| CSN | GPIO5 | GPIO7 |
| GDO0 | GPIO27 | GPIO10 |
| BOOT | GPIO0 | GPIO9（板載 BOOT 鍵） |
| LED | GPIO2 | GPIO8（板載 LED，多數 SuperMini 為低電平亮） |

C3 的 strapping 腳位（GPIO2/8/9）接外部電路時注意開機電平；
GDO0 是輸入腳、開機時電平不定，避免接在 strapping 腳上。

## 常見問題排查

- Serial 印 `PARTNUM/VERSION 不符`：先查 VCC 是否 3.3V、CSN/SCK/MISO/MOSI
  是否接反、模組是否為 433MHz 版。VERSION 預期 0x14。
- 初始化 OK 但完全收不到脈衝：查 GDO0 是否接到 GPIO27、天線是否裝上；
  把感測器貼近天線觸發一次，看 Serial 有無 `[433]` 輸出。
- 一直收到 unknown 噪聲：環境 433 噪聲或 AGC 太敏感，
  見 protocol-notes.md 的 AGC 調整說明。
- 距離太短：彈簧天線拉直/換鞭狀天線、模組遠離 ESP32 的 Wi-Fi 天線與
  開關電源、確認感測器電池電量。
