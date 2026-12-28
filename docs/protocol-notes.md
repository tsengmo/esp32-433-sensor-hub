# 433 協定筆記

本 hub 的接收方式：CC1101 設為 ASK/OOK 非同步串列模式，解調後的
位元流從 GDO0 輸出，ESP32 以中斷量每段高/低電平寬度（脈衝陣列），
再由各解碼器比對時序。也就是說韌體看到的不是 byte，而是
「高 500µs、低 1000µs、高 500µs、低 2000µs…」這類寬度序列。

## OOK 常見編碼

### PWM（脈寬調變）— 本專案兩個解碼器都是這類

用脈衝或間隔的寬度區分 0/1，frame 前通常有 sync（長間隔或特殊寬度），
且同一 frame 連發多次（2–10 次）對抗干擾，所以韌體要去重（2 秒窗）。

- **Nexus 類溫濕度（36 bit）**：高電平約 500µs 固定，
  低電平約 1000µs = 0、約 2000µs = 1，frame 前約 4000µs 低電平 sync。
  欄位：id[8] battery[1] forced[1] channel[2] temp[12 有號 /10]
  const[4]=1111 humidity[8]。參考 rtl_433 `nexus.c`。
- **EV1527（24 bit）**：sync = 高 1T + 低 31T；
  bit 0 = 高 1T + 低 3T，bit 1 = 高 3T + 低 1T（T 約 300–400µs，
  由感測器振盪電阻決定，個體差異大，解碼必須以比例而非絕對值判斷）。
  欄位：address[20] + data[4]。門窗/漏水多用 data 區分狀態，
  對應表各廠不同，必須實機觸發記錄。

其他 PWM 家族（規劃中，未寫解碼器）：Fine Offset / WH2 氣象站、
LaCrosse、Acurite、雨量/土壤感測器等，時序各異，新增前先查 rtl_433。

### Manchester

用電平跳變方向編碼 bit（高→低 = 1、低→高 = 0，或相反），
每 bit 固定長度。433 OOK 感測器較少用，**TPMS 幾乎都是
FSK + Manchester**（見下）。

### PPM / 其他

少數感測器用脈衝位置編碼或三態編碼（PT2262 類遙控），
遇到時先看 unknown 原始脈衝形態再決定解碼方式。

## rtl_433 參考方式

[rtl_433](https://github.com/merbanan/rtl_433) 是 433 感測器協定的
事實標準資料庫，`src/devices/*.c` 每個檔案是一個型號/家族的
時序參數與欄位定義（short/long width、reset limit、bit 數、欄位切法）。

新增/校準解碼器的流程：

1. 讓感測器觸發，dashboard 看 unknown 卡片的 `pulses_us` 陣列
   （正數 = 高電平 µs、負數 = 低電平 µs），或 Serial log。
2. 從脈衝形態判斷家族：bit 數、sync 形態、寬度比例。
3. 到 rtl_433 找對應 device 檔案，抄時序參數與欄位定義
   （注意授權：rtl_433 為 GPL，參數事實可參考，勿直接複製程式碼進
   本 MIT 專案）。
4. 在韌體寫解碼器（步驟見下），容差先放寬（±45%），實機再收緊。

## TPMS 為什麼要 FSK（重要）

TPMS 胎壓感測器絕大多數用 **FSK 調變**（載波在 433.92MHz 上下
±35–50kHz 跳動）+ Manchester 編碼，不是 OOK 開關載波。
本 hub 目前的 CC1101 暫存器設定是 OOK 非同步接收，
**同一時間只能收一種調變**，所以 TPMS 無法直接加解碼器就支援。

可行路線（實機階段三選一）：

| 路線 | 做法 | 取捨 |
|---|---|---|
| A. 第二顆 CC1101 | SPI 共用、CSN/GDO0 分開，一顆 OOK 一顆 FSK | 成本 +NT$110–300，兩邊都不漏收，推薦 |
| B. 分時切換 preset | 單顆 CC1101 輪流載入 OOK/FSK 暫存器組 | 會漏收；TPMS 發射間隔長、溫濕度連發，或可接受 |
| C. TPMS 另案 | 藍牙 TPMS 或現成接收器 | hub 保持純 OOK，系統多一個裝置 |

FSK 接收暫存器差異（路線 A/B 共用）：`MDMCFG2` 改 2-FSK、
`DEVIATN` 依感測器頻偏設定、RX 頻寬需涵蓋頻偏、
Manchester 解碼在脈衝層處理（GDO0 輸出的是解調位元流，
以固定 bit rate 切分）。韌體已留 `decodeTPMS()` stub 與
dashboard tpms 卡片，欄位規劃：`pressure_kpa`、`temp_c`、
`battery_ok`、`alarm`、`position`。

另注意：部分車款 TPMS 為 315MHz，買感測器/模組前確認頻段；
台灣車多為 433MHz（待實機確認目標車輛）。

## AGC 與噪聲調整

CC1101 OOK 接收的敏感度主要由 AGC 暫存器決定
（`AGCCTRL2/1/0`，韌體目前用常見起始值 0xC7/0x00/0xB2，未實機調）。

- 收不到遠處感測器、近處正常 → AGC 門檻太高或天線問題，
  先查天線，再放寬 `AGCCTRL2` MAGN_TARGET。
- 無訊號時 unknown 洗版 → AGC 太敏感把噪聲當訊號，
  調高門檻或收緊韌體噪聲過濾（`buildUnknownEvent` 門檻、
  `GLITCH_US`）。
- RX 頻寬目前 650kHz（容忍便宜感測器頻偏）；若已知感測器頻率準，
  可縮到 325kHz 降低噪聲（`MDMCFG4` CHANBW_E=1）。

## 新增解碼器步驟

1. 依上節流程拿到 unknown 原始脈衝，確認時序與欄位。
2. 在 `firmware/esp32_433_hub.ino` 新增函式，簽名固定：
   ```cpp
   static bool decodeXxx(const Pulse *p, uint16_t n, DecodedEvent &ev);
   ```
   成功時填 `ev.type`（topic 中段，如 `thermo`）、`ev.id`
   （裝置 id hex）、`ev.fieldsJson`（不含外層大括號的 JSON 欄位），
   回傳 `true`；不符回 `false`（不要部分填寫後回 true）。
3. 掃描式比對：不要假設 frame 從陣列開頭開始，先找 sync，
   再讀 bit；寬度判斷用 `nearUs()` 比例容差，不要寫死絕對值
   （EV1527 的 T、溫濕度子機時序都有個體差異）。
4. 加合理性檢查（濕度 ≤100、常數欄位、CRC 若有），避免噪聲誤判
   成真裝置——誤判比漏收更難除錯。
5. 把函式加進 `DECODERS[]` 陣列（專一性高的放前面）。
6. dashboard 若是新 type，在 `TYPE_LABEL` 與 `ICONS` 加對應，
   並在 `cardBody()` 加卡片版式；不加也能以預設 JSON 卡片顯示。
7. 更新 README 支援清單（已寫/規劃）與本文件。
