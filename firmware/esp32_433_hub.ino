/*
 * ESP32 433 Sensor Hub
 * =====================================================================
 * ESP32 + CC1101 接收 433.92 MHz 現成無線感測器（OOK/ASK），
 * 解碼後以 MQTT JSON 發布到 broker.emqx.io，topic: 433hub/<type>/<id>
 *
 * 【驗證狀態】未實機驗證。
 *   本韌體依 CC1101 datasheet 暫存器表與常見 OOK 非同步接收 preset
 *   （Flipper AM650 / rtl_433_ESP 同類設定）撰寫，尚未在實體
 *   ESP32 + CC1101 + 感測器上跑過。AGC 門檻、脈衝寬度容差、
 *   EV1527 data code 對應（開/關）都需要在實機上校準後才算完成。
 *
 * 【函式庫需求】（Arduino Library Manager 安裝）
 *   - WiFiManager (tzapu)
 *   - PubSubClient (Nick O'Leary)
 *   其餘 WiFi / SPI 為 ESP32 Arduino core 內建。
 *
 * 【接線】見 docs/wiring.md。預設為傳統 ESP32（ESP32-WROOM）腳位：
 *   CC1101 SCK=GPIO18  MISO=GPIO19  MOSI=GPIO23  CSN=GPIO5
 *   CC1101 GDO0=GPIO27（非同步串列資料輸出，中斷擷取脈衝）
 *   CC1101 VCC=3.3V（不可接 5V！） GND=GND
 *   若用 ESP32-C3 SuperMini，SPI 腳位不同，改下面 PIN_* 定義即可，
 *   但 GPIO27 在 C3 上不存在，GDO0 必須改接其他可用 GPIO。
 *
 * 【配網】
 *   1. 先試下方 WIFI_SSID / WIFI_PASSWORD 佔位符（改成自己的才有效；
 *      公開 repo 內永遠只放佔位符，不要把真實密碼 commit 進來）。
 *   2. 失敗或仍是佔位符 → 開 WiFiManager AP「433Hub-Setup」配網，
 *      設定存入 NVS，之後開機自動連。
 *   3. 長按 BOOT 鍵（GPIO0）3 秒 → 清除配網設定並重啟，回到 AP 配網。
 *
 * 【支援解碼器】
 *   - Nexus 類溫濕度（36 bit PWM，rtl_433 nexus / Rubicson 家族）
 *   - EV1527 門窗 / 漏水 / 遙控（24 bit PWM）
 *   - TPMS：僅介面 stub。TPMS 多為 FSK + Manchester，與 OOK 接收
 *     暫存器設定互斥，需另寫 FSK preset 切換或第二顆 CC1101，見
 *     decodeTPMS() 註解與 docs/protocol-notes.md。
 *   - 未知協定：原始脈衝寬度陣列上報（type=unknown），供離線分析
 *     後新增解碼器，步驟見 docs/protocol-notes.md。
 */

#include <WiFi.h>
#include <SPI.h>
#include <WiFiManager.h>
#include <PubSubClient.h>
#include <time.h>

// ---------------------------------------------------------------------
// 使用者設定
// ---------------------------------------------------------------------
// 公開 repo 佔位符：要寫死自家 Wi-Fi 請只改本機副本，不要 commit 真值。
static const char *WIFI_SSID     = "YOUR_WIFI_SSID";
static const char *WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

static const char *MQTT_BROKER = "broker.emqx.io";
static const uint16_t MQTT_PORT = 1883;
// topic: 433hub/<type>/<id>，例 433hub/thermo/3F、433hub/ev1527/A1B2C
static const char *MQTT_TOPIC_PREFIX = "433hub";

// ---------------------------------------------------------------------
// 腳位（傳統 ESP32；ESP32-C3 請自行改）
// ---------------------------------------------------------------------
static const int PIN_SCK  = 18;
static const int PIN_MISO = 19;
static const int PIN_MOSI = 23;
static const int PIN_CSN  = 5;
static const int PIN_GDO0 = 27;   // CC1101 非同步串列資料輸出
static const int PIN_BOOT = 0;    // BOOT 鍵，長按 3 秒重配網
static const int PIN_LED  = 2;    // 板載 LED（收到封包閃一下）

// ---------------------------------------------------------------------
// CC1101 暫存器位址（datasheet Table 43）
// ---------------------------------------------------------------------
namespace cc {
constexpr uint8_t IOCFG2   = 0x00;
constexpr uint8_t IOCFG1   = 0x01;
constexpr uint8_t IOCFG0   = 0x02;
constexpr uint8_t FIFOTHR  = 0x03;
constexpr uint8_t SYNC1    = 0x04;
constexpr uint8_t SYNC0    = 0x05;
constexpr uint8_t PKTLEN   = 0x06;
constexpr uint8_t PKTCTRL1 = 0x07;
constexpr uint8_t PKTCTRL0 = 0x08;
constexpr uint8_t ADDR     = 0x09;
constexpr uint8_t CHANNR   = 0x0A;
constexpr uint8_t FSCTRL1  = 0x0B;
constexpr uint8_t FSCTRL0  = 0x0C;
constexpr uint8_t FREQ2    = 0x0D;
constexpr uint8_t FREQ1    = 0x0E;
constexpr uint8_t FREQ0    = 0x0F;
constexpr uint8_t MDMCFG4  = 0x10;
constexpr uint8_t MDMCFG3  = 0x11;
constexpr uint8_t MDMCFG2  = 0x12;
constexpr uint8_t MDMCFG1  = 0x13;
constexpr uint8_t MDMCFG0  = 0x14;
constexpr uint8_t DEVIATN  = 0x15;
constexpr uint8_t MCSM2    = 0x16;
constexpr uint8_t MCSM1    = 0x17;
constexpr uint8_t MCSM0    = 0x18;
constexpr uint8_t FOCCFG   = 0x19;
constexpr uint8_t BSCFG    = 0x1A;
constexpr uint8_t AGCCTRL2 = 0x1B;
constexpr uint8_t AGCCTRL1 = 0x1C;
constexpr uint8_t AGCCTRL0 = 0x1D;
constexpr uint8_t WOREVT1  = 0x1E;
constexpr uint8_t WOREVT0  = 0x1F;
constexpr uint8_t WORCTRL  = 0x20;
constexpr uint8_t FREND1   = 0x21;
constexpr uint8_t FREND0   = 0x22;
constexpr uint8_t FSCAL3   = 0x23;
constexpr uint8_t FSCAL2   = 0x24;
constexpr uint8_t FSCAL1   = 0x25;
constexpr uint8_t FSCAL0   = 0x26;
constexpr uint8_t RCCTRL1  = 0x27;
constexpr uint8_t RCCTRL0  = 0x28;
constexpr uint8_t FSTEST   = 0x29;
constexpr uint8_t PTEST    = 0x2A;
constexpr uint8_t AGCTEST  = 0x2B;
constexpr uint8_t TEST2    = 0x2C;
constexpr uint8_t TEST1    = 0x2D;
constexpr uint8_t TEST0    = 0x2E;

// Command strobes
constexpr uint8_t SRES  = 0x30;  // Reset chip
constexpr uint8_t SFSTXON = 0x31;
constexpr uint8_t SXOFF = 0x32;
constexpr uint8_t SCAL  = 0x33;  // Calibrate freq synth
constexpr uint8_t SRX   = 0x34;  // Enter RX
constexpr uint8_t STX   = 0x35;
constexpr uint8_t SIDLE = 0x36;  // Exit RX/TX -> IDLE
constexpr uint8_t SWOR  = 0x38;
constexpr uint8_t SPWD  = 0x39;
constexpr uint8_t SFRX  = 0x3A;  // Flush RX FIFO
constexpr uint8_t SFTX  = 0x3B;
constexpr uint8_t SWORRST = 0x3C;
constexpr uint8_t SNOP  = 0x3D;

// Status registers（讀取時位址需 OR 0xC0，burst bit）
constexpr uint8_t PARTNUM = 0x30;  // 預期 0x00
constexpr uint8_t VERSION = 0x31;  // 預期 0x14（CC1101）或 0x04（CC1100E）
constexpr uint8_t RSSI    = 0x34;
constexpr uint8_t MARCSTATE = 0x35;
}  // namespace cc

// ---------------------------------------------------------------------
// CC1101 SPI 基本存取
// SPI: mode 0, MSB first。CSN 拉低後須等 MISO(SO) 拉低（晶片 ready）
// 才送第一個 byte，datasheet 規定；多數模組很快 ready，這裡做 timeout。
// ---------------------------------------------------------------------
static SPISettings ccSpi(4000000, MSBFIRST, SPI_MODE0);

static bool ccWaitReady() {
  uint32_t t0 = micros();
  while (digitalRead(PIN_MISO) == HIGH) {
    if (micros() - t0 > 1000) return false;  // 1ms 未 ready 視為異常
  }
  return true;
}

static uint8_t ccStrobe(uint8_t cmd) {
  SPI.beginTransaction(ccSpi);
  digitalWrite(PIN_CSN, LOW);
  ccWaitReady();
  uint8_t status = SPI.transfer(cmd);
  digitalWrite(PIN_CSN, HIGH);
  SPI.endTransaction();
  return status;
}

static void ccWriteReg(uint8_t addr, uint8_t value) {
  SPI.beginTransaction(ccSpi);
  digitalWrite(PIN_CSN, LOW);
  ccWaitReady();
  SPI.transfer(addr & 0x3F);  // R/W=0, burst=0
  SPI.transfer(value);
  digitalWrite(PIN_CSN, HIGH);
  SPI.endTransaction();
}

static uint8_t ccReadReg(uint8_t addr) {
  SPI.beginTransaction(ccSpi);
  digitalWrite(PIN_CSN, LOW);
  ccWaitReady();
  SPI.transfer((addr & 0x3F) | 0x80);  // R/W=1, burst=0（config reg）
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(PIN_CSN, HIGH);
  SPI.endTransaction();
  return v;
}

static uint8_t ccReadStatus(uint8_t addr) {
  SPI.beginTransaction(ccSpi);
  digitalWrite(PIN_CSN, LOW);
  ccWaitReady();
  SPI.transfer((addr & 0x3F) | 0xC0);  // status reg 必須 burst bit=1
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(PIN_CSN, HIGH);
  SPI.endTransaction();
  return v;
}

// RSSI 換算（datasheet §17.3）：dBm = raw/2 - 74（raw 為二補數）
static int ccReadRssiDbm() {
  int8_t raw = (int8_t)ccReadStatus(cc::RSSI);
  return (int)raw / 2 - 74;
}

// ---------------------------------------------------------------------
// CC1101 初始化：433.92 MHz / ASK-OOK / 非同步串列接收
//
// 頻率字：FREQ = f * 2^16 / f_XOSC，f_XOSC=26 MHz（模組晶振）
//   433.92e6 * 65536 / 26e6 = 1093553 = 0x10B071
//   -> FREQ2=0x10, FREQ1=0xB0, FREQ0=0x71（實際 433.9198 MHz）
//
// 非同步串列模式（PKTCTRL0 PKT_FORMAT=11）：CC1101 不做封包組裝，
// 解調後位元流直接從 GDO0 輸出（IOCFG0=0x0D Serial Data Output），
// 由 ESP32 中斷量脈衝寬度自行解碼。這是接收未知/多種 OOK 協定的
// 標準做法（rtl_433_ESP、Flipper AM preset 同理）。
//
// RX 頻寬約 650 kHz（MDMCFG4 CHANBW_E=0, CHANBW_M=1：
//   BW = 26e6 / (8*(4+1)*1) = 650 kHz），容忍便宜感測器頻偏；
// 代價是噪聲較多，靠後段脈衝寬度過濾與解碼器容差擋掉。
// AGC 設定為常見 OOK 起始值，實機需依環境噪聲微調（見 protocol-notes）。
// ---------------------------------------------------------------------
static bool cc1101Init() {
  pinMode(PIN_CSN, OUTPUT);
  digitalWrite(PIN_CSN, HIGH);
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CSN);
  delay(10);

  // 手動 reset 序列（datasheet §19.1.2）：CSN toggle 後下 SRES
  digitalWrite(PIN_CSN, LOW);  delayMicroseconds(10);
  digitalWrite(PIN_CSN, HIGH); delayMicroseconds(40);
  ccStrobe(cc::SRES);
  delay(10);

  uint8_t part = ccReadStatus(cc::PARTNUM);
  uint8_t ver  = ccReadStatus(cc::VERSION);
  Serial.printf("[CC1101] PARTNUM=0x%02X VERSION=0x%02X\n", part, ver);
  if (part != 0x00 || (ver != 0x14 && ver != 0x04)) {
    Serial.println("[CC1101] 警告：晶片 ID 不符，請查接線/供電（3.3V）");
    // 不直接放棄：仿冒/相容晶片 VERSION 可能不同，仍嘗試設定。
  }

  struct RegVal { uint8_t addr; uint8_t val; };
  static const RegVal regs[] = {
    {cc::IOCFG2,   0x0E},  // GDO2 = Carrier Sense（可不接，保留偵錯）
    {cc::IOCFG1,   0x2E},  // GDO1 = Hi-Z
    {cc::IOCFG0,   0x0D},  // GDO0 = Serial Data Output（非同步資料）
    {cc::FIFOTHR,  0x07},  // FIFO 門檻（async 模式不使用，保留預設）
    {cc::SYNC1,    0xD3},  // sync word（async 不使用）
    {cc::SYNC0,    0x91},
    {cc::PKTLEN,   0xFF},
    {cc::PKTCTRL1, 0x04},  // append status（async 不使用）
    {cc::PKTCTRL0, 0x32},  // PKT_FORMAT=11 非同步串列, LENGTH=10 無限長
    {cc::ADDR,     0x00},
    {cc::CHANNR,   0x00},
    {cc::FSCTRL1,  0x06},  // IF = 26e6/2^10 * 6 ≈ 152 kHz
    {cc::FSCTRL0,  0x00},
    {cc::FREQ2,    0x10},  // 433.92 MHz（見上方計算）
    {cc::FREQ1,    0xB0},
    {cc::FREQ0,    0x71},
    {cc::MDMCFG4,  0x17},  // BW 650kHz, DRATE_E=7
    {cc::MDMCFG3,  0x83},  // DRATE_M=131 -> 約 4.8 kBaud 取樣基準
    {cc::MDMCFG2,  0x30},  // MOD_FORMAT=011 ASK/OOK, SYNC_MODE=000 無 sync
    {cc::MDMCFG1,  0x02},  // FEC off, preamble 長度（async 不使用）
    {cc::MDMCFG0,  0xF8},  // 通道間距（單通道不用）
    {cc::DEVIATN,  0x00},  // OOK 無頻偏
    {cc::MCSM2,    0x07},  // RX timeout 關閉
    {cc::MCSM1,    0x30},  // CCA/收發後狀態（async 常駐 RX）
    {cc::MCSM0,    0x18},  // IDLE->RX 自動校準
    {cc::FOCCFG,   0x16},  // 頻偏補償（OOK 影響小，保留常用值）
    {cc::BSCFG,    0x1C},  // 位元同步（async 不使用）
    {cc::AGCCTRL2, 0xC7},  // AGC 目標/最大增益（OOK 起始值，待實機調）
    {cc::AGCCTRL1, 0x00},  // AGC 優先權/載波感測門檻
    {cc::AGCCTRL0, 0xB2},  // AGC 遲滯/濾波（OOK 常用值，待實機調）
    {cc::WOREVT1,  0x87},
    {cc::WOREVT0,  0x6B},
    {cc::WORCTRL,  0xFB},
    {cc::FREND1,   0xB6},  // RX 前端：LNA/混頻電流（OOK 常用值）
    {cc::FREND0,   0x10},  // TX PA index（本專案只收不發）
    {cc::FSCAL3,   0xE9},  // 以下 FSCAL/TEST 為 datasheet 建議值
    {cc::FSCAL2,   0x2A},
    {cc::FSCAL1,   0x00},
    {cc::FSCAL0,   0x1F},
    {cc::RCCTRL1,  0x41},
    {cc::RCCTRL0,  0x00},
    {cc::FSTEST,   0x59},
    {cc::PTEST,    0x7F},
    {cc::AGCTEST,  0x3F},
    {cc::TEST2,    0x81},
    {cc::TEST1,    0x35},
    {cc::TEST0,    0x09},
  };
  for (auto &r : regs) ccWriteReg(r.addr, r.val);

  // 回讀關鍵暫存器驗證 SPI 通訊真的有寫進去
  uint8_t f2 = ccReadReg(cc::FREQ2);
  uint8_t m2 = ccReadReg(cc::MDMCFG2);
  uint8_t p0 = ccReadReg(cc::PKTCTRL0);
  Serial.printf("[CC1101] 回讀 FREQ2=0x%02X MDMCFG2=0x%02X PKTCTRL0=0x%02X\n",
                f2, m2, p0);
  bool ok = (f2 == 0x10 && m2 == 0x30 && p0 == 0x32);

  ccStrobe(cc::SIDLE);
  ccStrobe(cc::SCAL);    // 校準頻率合成器
  delay(5);
  ccStrobe(cc::SRX);     // 進入 RX，GDO0 開始輸出解調位元流
  Serial.printf("[CC1101] 初始化%s，MARCSTATE=0x%02X（0x0D=RX）\n",
                ok ? "完成" : "異常", ccReadStatus(cc::MARCSTATE) & 0x1F);
  return ok;
}

// ---------------------------------------------------------------------
// 脈衝擷取（GDO0 中斷）
//
// ISR 在每個邊沿記錄「前一段電平持續了多久」，存成 Pulse 陣列：
//   level = 該段電平（1=有載波，0=無載波），durUs = 持續微秒。
// 主迴圈偵測 frame 間隔：最後一個邊沿後 FRAME_GAP_US 內無新邊沿，
// 或緩衝快滿，就把整段複製出來解碼。
//
// FRAME_GAP_US 取 8ms 的理由：
//   - Nexus 類 frame 間 sync gap 約 4ms，同一發射的多次重複
//     （通常連發 2~3 次）會被收進同一緩衝，解碼器掃描子 frame，
//     再靠去重擋掉重複上報。
//   - EV1527 sync 低電平約 31T（T≈300~400us，即 9~12ms），
//     每個重複 frame 會被切開各自解碼，同樣靠去重合併。
//   - 兩種切法解碼器都支援（掃描式），不依賴切分恰好對齊。
//
// 噪聲處理：短於 GLITCH_US 的脈衝多半是 AGC 噪聲，ISR 直接忽略該
// 邊沿（把相鄰同電平段合併計時），避免噪聲切碎真實脈衝。
// 註：無訊號時 GDO0 仍可能因噪聲跳動，緩衝會累積噪聲脈衝；
// 解碼失敗且脈衝數過多/過雜時不上報 unknown，避免洗版（見下方門檻）。
// ---------------------------------------------------------------------
struct Pulse {
  uint8_t  level;
  uint32_t durUs;
};

static const uint16_t MAX_PULSES   = 1024;
static const uint32_t FRAME_GAP_US = 8000;
static const uint32_t GLITCH_US    = 60;

static volatile Pulse    pulseBuf[MAX_PULSES];
static volatile uint16_t pulseCount = 0;
static volatile uint32_t lastEdgeUs = 0;
static volatile uint8_t  lastLevel  = 0;
static volatile bool     bufOverflow = false;

static void IRAM_ATTR onGdo0Edge() {
  uint32_t now = micros();
  uint8_t level = (uint8_t)digitalRead(PIN_GDO0);
  if (level == lastLevel) return;               // 同電平誤觸發
  uint32_t dur = now - lastEdgeUs;
  if (dur < GLITCH_US) return;                  // 毛刺：不切段，繼續計時
  if (pulseCount < MAX_PULSES) {
    pulseBuf[pulseCount].level = lastLevel;     // 剛結束的是前一段
    pulseBuf[pulseCount].durUs = dur;
    pulseCount++;
  } else {
    bufOverflow = true;
  }
  lastLevel = level;
  lastEdgeUs = now;
}

// 取出一段完整 frame（複製到 out），回傳脈衝數；0 = 尚無完整 frame。
// 呼叫端在 loop() 中輪詢。
static uint16_t takeFrame(Pulse *out, uint16_t outCap) {
  if (pulseCount == 0) return 0;
  uint32_t idleUs = micros() - lastEdgeUs;
  bool full = (pulseCount >= MAX_PULSES - 8) || bufOverflow;
  if (!full && idleUs < FRAME_GAP_US) return 0;  // frame 可能還沒結束

  noInterrupts();
  uint16_t n = pulseCount;
  if (n > outCap) n = outCap;
  for (uint16_t i = 0; i < n; i++) {
    out[i].level = pulseBuf[i].level;
    out[i].durUs = pulseBuf[i].durUs;
  }
  // 最後一段（目前電平，尚未被邊沿結束）若已 idle 夠久也算一段：
  // 例如 frame 以長低電平收尾，補上這段讓解碼器看得到收尾 gap。
  if (n < outCap && idleUs >= FRAME_GAP_US) {
    out[n].level = lastLevel;
    out[n].durUs = idleUs;
    n++;
  }
  pulseCount = 0;
  bufOverflow = false;
  lastEdgeUs = micros();
  interrupts();
  return n;
}

// ---------------------------------------------------------------------
// 解碼器介面
//
// 每個解碼器吃一段 Pulse 陣列，成功時填 DecodedEvent 並回 true。
// 主流程依序試所有解碼器，全失敗才走 unknown 原始脈衝上報。
// 新增感測器 = 寫一個符合此簽名的函式 + 加進 DECODERS 陣列，
// 步驟詳見 docs/protocol-notes.md。
//
// fieldsJson：不含外層大括號的 JSON 欄位字串，例
//   "\"temp_c\":25.3,\"humidity\":60"
// 主流程會再補上 hub / rssi / ts 後組成完整 payload。
// ---------------------------------------------------------------------
struct DecodedEvent {
  char type[16];       // thermo / ev1527 / tpms / unknown ...
  char id[24];         // 裝置 id（hex 字串，topic 最後一段）
  char fieldsJson[384];
};
typedef bool (*DecoderFn)(const Pulse *p, uint16_t n, DecodedEvent &ev);

// 寬度容差判斷：v 是否落在 [center*(1-tol), center*(1+tol)]
static bool nearUs(uint32_t v, uint32_t center, float tol = 0.45f) {
  return v >= (uint32_t)(center * (1.0f - tol)) &&
         v <= (uint32_t)(center * (1.0f + tol));
}

// ---------------------------------------------------------------------
// 解碼器 1：Nexus 類溫濕度（36 bit PWM）
// 參考 rtl_433 nexus.c（Rubicson / Nexus / TFA 等同家族子機）：
//   每 bit：高電平約 500us，低電平約 1000us = 0、約 2000us = 1
//   frame 前有約 4000us 低電平 sync gap，連發多次。
//   36 bit 欄位：id[8] battery[1] forced[1] channel[2]
//                temp[12, 有號, /10 = °C] const[4]=1111 humidity[8]
// 注意：不同廠牌子機時序/欄位可能略有差異（有些是高電平寬度編碼），
// 實機拿到 unknown 原始脈衝後對照 rtl_433 對應型號再微調本函式。
// ---------------------------------------------------------------------
static bool decodeNexus(const Pulse *p, uint16_t n, DecodedEvent &ev) {
  // 掃描 sync gap（低電平 3~5ms），其後嘗試讀 36 bit
  for (uint16_t s = 0; s + 2 < n; s++) {
    if (p[s].level != 0 || p[s].durUs < 3000 || p[s].durUs > 5500) continue;

    uint64_t bits = 0;
    uint16_t idx = s + 1;
    int got = 0;
    while (got < 36 && idx + 1 < n) {
      // 期望 (高 ~500us, 低 1000/2000us) 一組
      if (p[idx].level != 1 || !nearUs(p[idx].durUs, 500, 0.6f)) break;
      uint32_t low = p[idx + 1].durUs;
      int bit;
      if (nearUs(low, 1000))      bit = 0;
      else if (nearUs(low, 2000)) bit = 1;
      else break;
      bits = (bits << 1) | (uint64_t)bit;
      got++;
      idx += 2;
    }
    if (got != 36) continue;

    uint8_t  id       = (bits >> 28) & 0xFF;
    uint8_t  battery  = (bits >> 27) & 0x01;   // 1 = 電量正常
    uint8_t  forced   = (bits >> 26) & 0x01;   // 1 = 手動強制發射
    uint8_t  channel  = ((bits >> 24) & 0x03) + 1;
    int16_t  tempRaw  = (int16_t)((bits >> 12) & 0xFFF);
    if (tempRaw & 0x800) tempRaw -= 0x1000;    // 12-bit 二補數
    uint8_t  constant = (bits >> 8) & 0x0F;
    uint8_t  humidity = bits & 0xFF;
    if (constant != 0x0F) continue;            // 家族常數欄位，不符就不是
    if (humidity > 100) continue;              // 濕度合理性檢查

    snprintf(ev.type, sizeof(ev.type), "thermo");
    snprintf(ev.id, sizeof(ev.id), "%02X", id);
    snprintf(ev.fieldsJson, sizeof(ev.fieldsJson),
             "\"temp_c\":%.1f,\"humidity\":%u,\"channel\":%u,"
             "\"battery_ok\":%s,\"forced\":%s,\"protocol\":\"nexus36\"",
             tempRaw / 10.0f, humidity, channel,
             battery ? "true" : "false", forced ? "true" : "false");
    return true;
  }
  return false;
}

// ---------------------------------------------------------------------
// 解碼器 2：EV1527（門窗 / 漏水 / 遙控，24 bit PWM）
// EV1527 編碼晶片時序（T 由振盪電阻決定，常見 300~400us）：
//   sync：高 1T、低 31T
//   bit 0：高 1T、低 3T；bit 1：高 3T、低 1T
//   24 bit = address[20] + data[4]
// 門窗/漏水感測器多用 data nibble 區分狀態（例開=0xA、關=0xE，
// 各廠不同），本韌體只上報原始 data code，不臆測對應關係；
// 實機觸發開/關各一次，從 dashboard 記下 code 後，
// 在 dashboard 或下方 TODO 處做對應表。
// TODO(實機)：建立 address -> 類型/名稱對應（door/leak）與
//             data code -> open/closed/alarm 對應表（學習模式）。
// ---------------------------------------------------------------------
static bool decodeEV1527(const Pulse *p, uint16_t n, DecodedEvent &ev) {
  // 掃描 sync：高脈衝後接約 31 倍長的低電平
  for (uint16_t s = 0; s + 2 < n; s++) {
    if (p[s].level != 1) continue;
    uint32_t tHigh = p[s].durUs;
    if (tHigh < 120 || tHigh > 700) continue;          // T 合理範圍
    if (p[s + 1].level != 0) continue;
    uint32_t ratio = p[s + 1].durUs / tHigh;
    if (ratio < 20 || ratio > 45) continue;            // 約 31T

    // 以 sync 高脈衝為 T 基準，讀後續 24 bit
    uint32_t T = tHigh;
    uint32_t bits = 0;
    uint16_t idx = s + 2;
    int got = 0;
    while (got < 24 && idx + 1 < n) {
      if (p[idx].level != 1) break;
      uint32_t hi = p[idx].durUs, lo = p[idx + 1].durUs;
      int bit;
      if (nearUs(hi, T) && nearUs(lo, 3 * T))      bit = 0;
      else if (nearUs(hi, 3 * T) && nearUs(lo, T)) bit = 1;
      else break;
      bits = (bits << 1) | (uint32_t)bit;
      got++;
      idx += 2;
    }
    if (got != 24) continue;

    uint32_t address = (bits >> 4) & 0xFFFFF;
    uint8_t  data    = bits & 0x0F;
    snprintf(ev.type, sizeof(ev.type), "ev1527");
    snprintf(ev.id, sizeof(ev.id), "%05X", (unsigned)address);
    snprintf(ev.fieldsJson, sizeof(ev.fieldsJson),
             "\"data\":%u,\"data_hex\":\"%X\",\"code\":\"%06X\","
             "\"t_us\":%u,\"protocol\":\"ev1527\"",
             data, data, (unsigned)bits, (unsigned)T);
    return true;
  }

  // 後備路徑：frame 切分把 sync 低電平吃掉時（見 FRAME_GAP_US 說明），
  // 緩衝可能只剩 24 bit 本體。以最短高脈衝估 T 再試一次。
  if (n >= 48 && n <= 60) {
    uint32_t minHi = UINT32_MAX;
    for (uint16_t i = 0; i < n; i++)
      if (p[i].level == 1 && p[i].durUs < minHi) minHi = p[i].durUs;
    if (minHi >= 120 && minHi <= 700) {
      // 找第一個高脈衝當起點
      uint16_t start = 0;
      while (start < n && p[start].level != 1) start++;
      uint32_t bits = 0;
      int got = 0;
      uint16_t idx = start;
      while (got < 24 && idx + 1 < n) {
        if (p[idx].level != 1) break;
        uint32_t hi = p[idx].durUs, lo = p[idx + 1].durUs;
        int bit;
        if (nearUs(hi, minHi) && nearUs(lo, 3 * minHi))      bit = 0;
        else if (nearUs(hi, 3 * minHi) && nearUs(lo, minHi)) bit = 1;
        else break;
        bits = (bits << 1) | (uint32_t)bit;
        got++;
        idx += 2;
      }
      if (got == 24) {
        uint32_t address = (bits >> 4) & 0xFFFFF;
        uint8_t  data    = bits & 0x0F;
        snprintf(ev.type, sizeof(ev.type), "ev1527");
        snprintf(ev.id, sizeof(ev.id), "%05X", (unsigned)address);
        snprintf(ev.fieldsJson, sizeof(ev.fieldsJson),
                 "\"data\":%u,\"data_hex\":\"%X\",\"code\":\"%06X\","
                 "\"t_us\":%u,\"protocol\":\"ev1527-nosync\"",
                 data, data, (unsigned)bits, (unsigned)minHi);
        return true;
      }
    }
  }
  return false;
}

// ---------------------------------------------------------------------
// 解碼器 3（stub）：TPMS 胎壓
// TODO：TPMS 絕大多數是 FSK（頻偏約 ±35~50 kHz）+ Manchester 編碼，
// 與目前 OOK 非同步接收的暫存器設定互斥，無法在同一設定下同時收。
// 可行路線（擇一，實機階段決定）：
//   A. 第二顆 CC1101 專收 FSK TPMS（SPI 共用、CSN/GDO0 分開），
//      暫存器改 MDMCFG2=2-FSK、DEVIATN 依感測器規格、
//      頻率多為 433.92 MHz（部分車款 315 MHz，台灣車多 433）。
//   B. 單顆 CC1101 分時切換 OOK/FSK preset 輪詢（會漏收，
//      TPMS 發射間隔長、溫濕度連發，實務上或許可接受）。
//   C. TPMS 改用現成接收模組/藍牙 TPMS，本 hub 只收 OOK 家族。
// 欄位規劃：id=感測器 ID、pressure_kpa、temp_c、battery_ok、
//           alarm（快速漏氣旗標）。dashboard 已預留 tpms 卡片。
// 目前回 false，不攔截任何 frame。
// ---------------------------------------------------------------------
static bool decodeTPMS(const Pulse *p, uint16_t n, DecodedEvent &ev) {
  (void)p; (void)n; (void)ev;
  return false;  // TODO: 需 FSK preset，見上方註解
}

// 解碼器註冊表：順序即嘗試順序，專一性高的放前面。
static const DecoderFn DECODERS[] = {
  decodeNexus,
  decodeEV1527,
  decodeTPMS,   // stub，永遠回 false
};
static const size_t DECODER_COUNT = sizeof(DECODERS) / sizeof(DECODERS[0]);

// ---------------------------------------------------------------------
// 未知協定上報
// 解碼全失敗、但脈衝形態像真實 frame（非純噪聲）時，把原始脈衝
// 寬度陣列上報到 433hub/unknown/<hash>，供離線對照 rtl_433
// 新增解碼器。id 用脈衝序列的簡單 hash，同一未知裝置會落在
// 同一張 dashboard 卡片（hash 只取寬度量化值，容忍小幅抖動）。
// 噪聲門檻：脈衝數 16~400、至少 8 個高脈衝落在 80us~3ms、
// 平均寬度不過小；不符就靜默丟棄，避免噪聲洗版 MQTT。
// ---------------------------------------------------------------------
static bool buildUnknownEvent(const Pulse *p, uint16_t n, DecodedEvent &ev) {
  if (n < 16 || n > 400) return false;
  int plausibleHigh = 0;
  uint32_t hash = 2166136261u;  // FNV-1a offset basis
  for (uint16_t i = 0; i < n; i++) {
    if (p[i].level == 1 && p[i].durUs >= 80 && p[i].durUs <= 3000)
      plausibleHigh++;
    // 寬度量化到 100us 再 hash，降低時序抖動造成的 id 漂移
    uint32_t q = (p[i].durUs + 50) / 100;
    hash ^= (q & 0xFF) | (p[i].level ? 0x100 : 0);
    hash *= 16777619u;
  }
  if (plausibleHigh < 8) return false;

  snprintf(ev.type, sizeof(ev.type), "unknown");
  snprintf(ev.id, sizeof(ev.id), "%08X", (unsigned)hash);

  // 脈衝陣列只上報前 120 段，避免 MQTT payload 過大
  // （PubSubClient 預設 buffer 256 byte，下方 setBufferSize 放大）。
  int off = snprintf(ev.fieldsJson, sizeof(ev.fieldsJson),
                     "\"pulse_count\":%u,\"pulses_us\":[", n);
  uint16_t show = n < 120 ? n : 120;
  for (uint16_t i = 0; i < show && off < (int)sizeof(ev.fieldsJson) - 16; i++) {
    off += snprintf(ev.fieldsJson + off, sizeof(ev.fieldsJson) - off,
                    "%s%ld", i ? "," : "",
                    (long)(p[i].level ? (int32_t)p[i].durUs
                                      : -(int32_t)p[i].durUs));
  }
  snprintf(ev.fieldsJson + off, sizeof(ev.fieldsJson) - off, "]");
  return true;
}

// ---------------------------------------------------------------------
// 去重：感測器通常連發同一 frame 2~10 次，2 秒內相同
// type+id+欄位內容只上報一次。
// ---------------------------------------------------------------------
struct DedupEntry {
  char key[64];
  uint32_t lastMs;
};
static DedupEntry dedupTable[16];
static const uint32_t DEDUP_WINDOW_MS = 2000;

static bool isDuplicate(const DecodedEvent &ev) {
  char key[64];
  // fieldsJson 太長，取前段 + 長度做指紋即可（同裝置同值會相同）
  snprintf(key, sizeof(key), "%s/%s/%.40s/%u",
           ev.type, ev.id, ev.fieldsJson, (unsigned)strlen(ev.fieldsJson));
  uint32_t now = millis();
  int freeSlot = -1, oldest = 0;
  for (int i = 0; i < 16; i++) {
    if (dedupTable[i].key[0] == '\0') { freeSlot = i; continue; }
    if (strcmp(dedupTable[i].key, key) == 0) {
      if (now - dedupTable[i].lastMs < DEDUP_WINDOW_MS) return true;
      dedupTable[i].lastMs = now;
      return false;
    }
    if (dedupTable[i].lastMs < dedupTable[oldest].lastMs) oldest = i;
  }
  int slot = (freeSlot >= 0) ? freeSlot : oldest;
  strncpy(dedupTable[slot].key, key, sizeof(dedupTable[slot].key) - 1);
  dedupTable[slot].key[sizeof(dedupTable[slot].key) - 1] = '\0';
  dedupTable[slot].lastMs = now;
  return false;
}

// ---------------------------------------------------------------------
// Wi-Fi / MQTT
// ---------------------------------------------------------------------
static WiFiClient wifiClient;
static PubSubClient mqtt(wifiClient);
static char hubId[16] = "hub";  // 由 MAC 後 3 byte 組成，setup 時填

static bool wifiConnect() {
  // 1) 寫死的 SSID（非佔位符時）先試
  if (strcmp(WIFI_SSID, "YOUR_WIFI_SSID") != 0) {
    Serial.printf("[WiFi] 嘗試連 %s ...\n", WIFI_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) {
      delay(250);
      Serial.print(".");
    }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) return true;
    Serial.println("[WiFi] 寫死設定連不上，改走 WiFiManager 配網");
  }

  // 2) WiFiManager：先用 NVS 已存設定，失敗開 AP「433Hub-Setup」
  WiFiManager wm;
  wm.setConfigPortalTimeout(180);  // AP 配網等 3 分鐘，逾時重啟再試
  bool ok = wm.autoConnect("433Hub-Setup");
  if (!ok) {
    Serial.println("[WiFi] 配網逾時，3 秒後重啟");
    delay(3000);
    ESP.restart();
  }
  return true;
}

static void mqttEnsureConnected() {
  if (mqtt.connected()) return;
  static uint32_t lastTryMs = 0;
  if (millis() - lastTryMs < 5000) return;  // 5 秒重試一次，不阻塞接收
  lastTryMs = millis();

  char clientId[40];
  snprintf(clientId, sizeof(clientId), "433hub-%s", hubId);
  char willTopic[48];
  snprintf(willTopic, sizeof(willTopic), "%s/hub/%s/status",
           MQTT_TOPIC_PREFIX, hubId);
  Serial.printf("[MQTT] 連 %s:%u ...\n", MQTT_BROKER, MQTT_PORT);
  if (mqtt.connect(clientId, willTopic, 0, true, "offline")) {
    Serial.println("[MQTT] 已連線");
    mqtt.publish(willTopic, "online", true);
  } else {
    Serial.printf("[MQTT] 連線失敗 state=%d\n", mqtt.state());
  }
}

// 組 JSON 並發布：{...fields, "hub":..., "rssi":..., "ts":...}
// ts 為 Unix 秒（NTP 同步後）；未同步時為開機後秒數的負值標記，
// dashboard 以收到時間為準顯示，ts 僅供除錯排序。
static void publishEvent(const DecodedEvent &ev, int rssiDbm) {
  char topic[64];
  snprintf(topic, sizeof(topic), "%s/%s/%s",
           MQTT_TOPIC_PREFIX, ev.type, ev.id);

  time_t now = time(nullptr);
  long ts = (now > 1700000000) ? (long)now : -(long)(millis() / 1000);

  char payload[640];
  snprintf(payload, sizeof(payload),
           "{%s,\"hub\":\"%s\",\"rssi\":%d,\"ts\":%ld}",
           ev.fieldsJson, hubId, rssiDbm, ts);

  Serial.printf("[433] %s %s\n", topic, payload);
  if (mqtt.connected()) {
    if (!mqtt.publish(topic, payload)) {
      Serial.println("[MQTT] publish 失敗（payload 過大或斷線）");
    }
  }
  digitalWrite(PIN_LED, HIGH);
  delay(30);
  digitalWrite(PIN_LED, LOW);
}

// ---------------------------------------------------------------------
// BOOT 長按 3 秒重配網（loop 中輪詢，不用中斷避免誤觸）
// ---------------------------------------------------------------------
static void checkBootButton() {
  static uint32_t pressedSince = 0;
  if (digitalRead(PIN_BOOT) == LOW) {
    if (pressedSince == 0) pressedSince = millis();
    if (millis() - pressedSince >= 3000) {
      Serial.println("[BOOT] 長按 3 秒：清除配網設定並重啟");
      WiFiManager wm;
      wm.resetSettings();
      delay(500);
      ESP.restart();
    }
  } else {
    pressedSince = 0;
  }
}

// ---------------------------------------------------------------------
// setup / loop
// ---------------------------------------------------------------------
static Pulse frameBuf[MAX_PULSES];

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32 433 Sensor Hub（未實機驗證版）===");

  pinMode(PIN_BOOT, INPUT_PULLUP);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_GDO0, INPUT);

  // hub id = MAC 後 3 byte
  uint8_t mac[6];
  WiFi.macAddress(mac);
  snprintf(hubId, sizeof(hubId), "%02X%02X%02X", mac[3], mac[4], mac[5]);
  Serial.printf("[Hub] id=%s\n", hubId);

  wifiConnect();
  Serial.printf("[WiFi] 已連線 IP=%s RSSI=%d\n",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());
  configTime(8 * 3600, 0, "pool.ntp.org", "time.google.com");  // Asia/Taipei

  mqtt.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt.setBufferSize(1024);       // unknown 脈衝陣列 payload 較大
  mqtt.setKeepAlive(30);
  mqttEnsureConnected();

  if (!cc1101Init()) {
    Serial.println("[CC1101] 初始化異常，仍繼續（檢查接線後重啟）");
  }

  lastLevel = (uint8_t)digitalRead(PIN_GDO0);
  lastEdgeUs = micros();
  attachInterrupt(digitalPinToInterrupt(PIN_GDO0), onGdo0Edge, CHANGE);
  Serial.println("[433] 開始接收 433.92 MHz OOK ...");
}

void loop() {
  checkBootButton();

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] 斷線，嘗試重連");
    WiFi.reconnect();
    delay(1000);
  }
  mqttEnsureConnected();
  mqtt.loop();

  uint16_t n = takeFrame(frameBuf, MAX_PULSES);
  if (n == 0) return;

  // RSSI 在 frame 結束後讀：讀到的是當下（多半已無載波）的值，
  // 僅供參考、非該 frame 峰值。實機若要準確 RSSI，改在 frame
  // 進行中由 carrier sense（GDO2）觸發讀取，或取多次最大值。
  int rssi = ccReadRssiDbm();

  DecodedEvent ev;
  bool decoded = false;
  for (size_t i = 0; i < DECODER_COUNT; i++) {
    if (DECODERS[i](frameBuf, n, ev)) { decoded = true; break; }
  }
  if (!decoded) decoded = buildUnknownEvent(frameBuf, n, ev);
  if (!decoded) return;               // 純噪聲，丟棄
  if (isDuplicate(ev)) return;        // 2 秒去重
  publishEvent(ev, rssi);
}
