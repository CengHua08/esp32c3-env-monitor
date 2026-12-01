/*
 * 封闭空间多源环境监测终端 (ESP32-C3)
 * ------------------------------------------------------------
 * 复现基线: abdurrafayk900-ship-it/esp32-env-monitor (MIT)
 * 改造点: ESP32-C3 引脚重排 / SHT30 替换 BME280 / 增加 MQ-2 /
 *         板载 OLED(SSD1312) / 自适应基线 / 三级报警+迟滞 /
 *         趋势预警 / Web 配置 + 报警日志 + CSV / AP+STA 双模
 *         v1.4: 网页配网（扫描选网 → 异步连接 → 成功才写 NVS → 掉线自愈），
 *               设计参考另一个 ESP32 项目的 WiFi 状态机（net_service.h）
 *
 * 依赖库(库管理器安装):
 *   Adafruit SHT31 Library, Adafruit BusIO, BH1750, U8g2
 *
 * 开发板: ESP32C3 Dev Module (esp32 core 4.0.0)
 * 烧录设置: USB CDC On Boot = Enabled, Flash 4MB, Partition Default
 *
 * 安全提示: 本程序不会自动烧录；上传前确认目标 COM 口。
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Preferences.h>
#include <Adafruit_SHT31.h>
#include <BH1750.h>
#include <U8g2lib.h>
#include <ESPmDNS.h>
#include <esp_system.h>
#include <esp_attr.h>
#include <math.h>
#include <time.h>

#include "page.h"

// ======================= 用户配置区 =======================
static const char *AP_SSID = "EnvMon-C3";       // 设备自身热点(演示保底，始终保留)
static const char *AP_PASS = "12345678";
static const char *MDNS_NAME = "envmon-c3";
// STA 凭据不再写死在代码里：首次开机为空，手机连热点后在网页里扫描/输入，
// 连接成功后写入 NVS（键 ssid/pass），之后每次开机自动重连。

// 引脚(天问 ESP32C3-Pro: OLED 5/6, 板载LED 7; 其余按排针丝印)
#define PIN_SDA          5
#define PIN_SCL          6
#define PIN_MQ2          0     // ADC1_CH0, 必须用 GPIO0~4
#define PIN_MQ135        1     // ADC1_CH1
#define PIN_BUZZER       3     // 有源蜂鸣器, 高电平触发
#define PIN_LED          4     // 外部报警灯
#define PIN_LED_ONBOARD  7     // 板载LED(心跳)
#define PIN_DHT          10
#define PIN_BTN          9     // 板载 BOOT 键(GPIO9)，测试打点用
#define USE_DHT          0     // 没装 DHT 库就保持 0
#define USE_BTN          1
#define USE_OLED         1
#define OLED_CTRL        1306  // 实测本板 SSD1306 兼容；花屏再改 1312
#define USE_ONBOARD_LED  1

#define OLED_ADDR        0x3C
#define SHT_ADDR_A       0x44
#define SHT_ADDR_B       0x45
#define BH_ADDR          0x23
#define DIV_RATIO        1.0f  // 3.3V直连=1.0; 5V+10k/20k=1.5; 5V+10k/10k=2.0

// 采样与算法参数
#define SAMPLE_MS        1000
#define LEARN_MS         30000
#define LEARN_SAMPLES    60
#define HIST_MS          10000
#define HIST_N           120
#define TREND_SLOPE      25
#define HYST_SAMPLES     5
#define SILENCE_MS       60000
#define SENSOR_RETRY_MS  5000   // 传感器离线后的总线恢复尝试周期
#define SHT_FAIL_LIMIT   3      // 连续失败达到该次数判定离线（原为 5，且当时不会重连）
#define BH_FAIL_LIMIT    3
#define TIME_LOCK_MS     60000  // 等 NTP 对时的上限：超时后本次上电锁定为开机秒数

// 3.3V 加热的阈值模型：基线 + max(固定裕度, 基线×30%, 6×MAD)。
// 裕度已按原 1.2 倍 2 级线折算（原 200×1.2=240、25%×1.2=30%），
// 因此 effTh 返回的就是 2 级实际报警线，网页/串口显示的 TH 不再和 2 级点错位。
#define TH_ABS_MARGIN     240
#define TH_REL_PCT        0.30f
#define TH_MAX_MARGIN     1500
// 分级倍数（value = base + k×裕度）：2 级固定为 1.0（= 显示的 TH），
// 只把 3 级拉到 1.5，避免瞬时跳变直接长鸣
#define LV1_RATIO         0.8f
#define LV2_RATIO         1.0f
#define LV3_RATIO         1.5f

// 智能预热：冷启动最多 120s；15s 窗口走平且不再下降，再连续确认 5s 提前退出
#define WARMUP_MAX_MS      120000
#define WARMUP_WIN         15
#define WARMUP_STABLE_N    5
#define WARMUP_RANGE_MAX   40    // 15s 窗口峰峰值上限（counts，喂 EMA 后放宽）
#define WARMUP_NETDROP_MAX 10    // 15s 首尾均值允许的净下降（counts）
#define POST_WARMUP_MS     90000 // 预热结束后 90s：仍在回落则锁住 2/3 级
#define RISE_CONFIRM_N     3     // 连续 3s 超过当前等级才升级

// RTC 内存运行标记：区分"冷上电/刚烧录"与"热复位"。
// 软件复位（烧录后自动复位、看门狗）不会清 RTC；拔电才会。上次运行不足 30s
// 时仍按冷启动处理——避免"上电几秒就烧录"被误判成热机而跳过预热。
#define RTC_RUN_MAGIC      0x454E5635u   // 'ENV5'
#define RTC_WARM_MIN_SEC   30

// 运行期基线慢速向下收敛（只降不升，几分钟级别）
#define DRIFT_PERIOD_MS    60000
#define DRIFT_DEADBAND     15
#define DRIFT_MAX_STEP     10
#define DRIFT_SAVE_DELTA   40
#define DRIFT_SAVE_MIN_MS  600000
// NVS 基线比当前读数高 25% 以上并持续 15s：判定为虚高，自动重学一次
#define AUTO_RELEARN_PCT   0.25f
#define AUTO_RELEARN_MS    15000

// 没有任何可用基线时的降级标称值：宁可偏灵敏，也不要退化成 TH=4000 永不报警
#define NOMINAL_BASE2    1500
#define NOMINAL_BASE135  700

#define FW_VER "1.5"

#if USE_DHT
#include <DHT.h>
DHT dht(PIN_DHT, DHT11);
#endif

// ======================= 对象 =======================
WebServer server(80);
Preferences prefs;
Adafruit_SHT31 sht;
BH1750 lightMeter;
#if USE_OLED
#if OLED_CTRL == 1312
U8G2_SSD1312_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, PIN_SCL, PIN_SDA);
#else
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, PIN_SCL, PIN_SDA);
#endif
#endif

// ======================= 数据结构 =======================
struct Point {
  uint32_t t;
  int16_t  mq2, mq135;
  uint16_t lux;
  int16_t  t10, h10;
  uint8_t  lv;
};
struct LogEntry {
  uint32_t t;
  uint16_t dur;
  uint8_t  lv;
  char     reason[96];      // 原 44 字节：同时命中多个异常时会把汉字劈成半个
};

Point    hist[HIST_N];
uint16_t histHead = 0, histCount = 0;
uint32_t lastHist = 0;

LogEntry logs[12];
uint8_t  logHead = 0, logCount = 0;
int8_t   activeLog = -1;
uint32_t activeStart = 0;
uint16_t alarmCount = 0;

// 基线学习
bool     learning = false;
bool     baseValid = false;
uint32_t learnStart = 0, lastLearnSample = 0, lastLearnFail = 0;
int      learnBuf2[LEARN_SAMPLES], learnBuf135[LEARN_SAMPLES];
uint8_t  learnN = 0, learnRetry = 0;

// 基线/阈值
int   baseMq2 = 0, baseMq135 = 0;
float madMq2 = 0, madMq135 = 0;
int   thMq2 = 0, thMq135 = 0;
float thTempHigh = 32.0f, thTempLow = 5.0f;
float thHumHigh = 80.0f, thHumLow = 20.0f;
float thLuxLow = 20.0f;
bool  adaptive = true;

// 重学失败时回滚用的上一份可用基线
int   bkBaseMq2 = 0, bkBaseMq135 = 0;
float bkMadMq2 = 0, bkMadMq135 = 0;
bool  bkValid = false;

// 实时值
float curT = NAN, curH = NAN, curLux = NAN;
int   rawMq2 = 0, rawMq135 = 0;
int   curMq2 = 0, curMq135 = 0;
float emaMq2 = NAN, emaMq135 = NAN;
uint8_t curLevel = 0, levelHold = 0, lastLevel = 0;
int   curScore = 100;
bool  trend = false, lastTrend = false;
bool  luxLow = false;   // 光照偏低：仅提示，不参与分级/评分/报警
char  reason[128] = "环境正常";

// 传感器健康
bool     shtOk = false, bhOk = false, oledOk = false;
uint8_t  shtFail = 0, bhFail = 0;
bool     mq2Fault = false, mq135Fault = false;
uint8_t  mq2Bad = 0, mq135Bad = 0;
uint32_t lastSensorRetry = 0;
uint8_t  shtAddr = 0;      // 实际应答的 SHT30 地址（0x44/0x45/0=无）

// 趋势（MQ-2 / MQ-135 各一条 10 点滑窗）
int     trendBuf2[10], trendBuf135[10];
uint8_t trendN2 = 0, trendIdx2 = 0, trendN135 = 0, trendIdx135 = 0;
bool    trend2 = false, trend135 = false;

// 预热 / 基线自适应状态
bool     warmup = false;               // 预热期：只显示读数，屏蔽气体分级与声光
bool     pendingLearn = false;         // 无可用基线：等预热结束再学
uint32_t warmupStart = 0, warmupEndMs = 0;
int      warmHist2[WARMUP_WIN], warmHist135[WARMUP_WIN];
uint8_t  warmIdx = 0, warmN = 0, warmStable = 0;
uint8_t  risePendingLv = 0, riseCnt = 0;   // 上升确认（连续 N 秒才升级）
float    emaHist2[5] = {NAN, NAN, NAN, NAN, NAN};   // 5s 前 EMA，用于判"仍在回落"
float    emaHist135[5] = {NAN, NAN, NAN, NAN, NAN};
uint8_t  emaIdx = 0, emaN = 0;
uint32_t lastDriftMs = 0, lastBaseSaveMs = 0;
int      savedBaseMq2 = 0, savedBaseMq135 = 0;      // 上次落盘的基线
bool     driftLow2 = false, driftLow135 = false;    // 上一检查周期是否偏低
bool     autoRelearnDone = false;
uint32_t lowBaseSince = 0;
// RTC 慢速内存（不初始化）：软复位/看门狗后仍在，拔电清空
RTC_NOINIT_ATTR uint32_t rtcRunMagic;
RTC_NOINIT_ATTR uint32_t rtcRunSec;

// ======================= WiFi (STA) 状态 =======================
// 状态机设计参考另一个 ESP32 项目：IDLE → SCANNING(异步扫描) → CONNECTING(轮询) → IDLE。
// 三条铁律（都是上板踩过的）：
//   1. 候选凭据先验证后保存：网页换网失败时 NVS 里的旧配置必须完好
//   2. connStart 前先 WiFi.disconnect() + setAutoReconnect(false)：否则 SDK
//      自动重连还在途，扫描/begin 会报 "sta is connecting, cannot set config" 并卡死
//   3. AP 始终不断开：EnvMon-C3 是断网时唯一的访问入口，也是演示保底
enum class WifiPhase : uint8_t { OFFLINE, SCANNING, CONNECTING, ONLINE };
enum class WifiOp : uint8_t { NONE, SWITCHING, OK, FAIL };
enum class ConnStep : uint8_t { IDLE, SCANNING, CONNECTING };

char staSsid[33] = "";        // 已保存凭据（NVS）
char staPass[64] = "";

static ConnStep connStep = ConnStep::IDLE;
static char     connSsid[33] = "";
static char     connPass[64] = "";
static bool     connSave = false;      // 成功后写 NVS：网页换网=是；开机/自愈=否
static uint32_t connT0 = 0, connTimeoutMs = 15000;
static WifiPhase wifiPhase = WifiPhase::OFFLINE;
static WifiOp    wifiOp = WifiOp::NONE;
static char      wifiOpSsid[33] = "";
static char      netMsg[96] = "";   // 含 SSID 的提示语最长约 70 字节，48 会把汉字截成半个
static bool      netWasUp = false;
static uint32_t dropSinceMs = 0, retryAtMs = 0;

// 网络/输出
char     ipBuf[16] = "0.0.0.0";
bool     staOk = false;
uint32_t silenceUntil = 0;
uint32_t lastSample = 0, lastOled = 0, lastNet = 0, lastOut = 0, lastSerial = 0;
uint32_t bootMs = 0;

// ======================= 工具 =======================
static int medianInPlace(int *a, int n) {
  for (int i = 1; i < n; i++) {
    int v = a[i], j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
  return a[n / 2];
}

static float madFrom(int *a, int n, int med) {
  int d[LEARN_SAMPLES];
  for (int i = 0; i < n; i++) d[i] = abs(a[i] - med);
  int m = medianInPlace(d, n);
  return 1.4826f * (float)m;
}

// UTF-8 安全截断：按字节截断会把一个汉字的 3 个字节劈开，导出的 CSV/JSON 末尾变乱码。
// 这里回退到字符起始字节（0b10xxxxxx 是续字节）。
static void copyUtf8Trunc(char *dst, size_t cap, const char *src) {
  size_t n = strlen(src);
  if (n >= cap) {
    n = cap - 1;
    while (n > 0 && ((uint8_t)src[n] & 0xC0) == 0x80) n--;
  }
  memcpy(dst, src, n);
  dst[n] = 0;
}

// JSON 字符串转义：SSID 允许出现引号/反斜杠，直接拼进 JSON 会把前端解析打断。
// 控制字符替换成空格；中文 UTF-8 原样保留（网页按 UTF-8 解码）。
static void jsonEsc(char *dst, size_t cap, const char *src) {
  size_t o = 0;
  for (; src && *src && o + 7 < cap; src++) {
    unsigned char c = (unsigned char)*src;
    if (c == '"' || c == '\\') { dst[o++] = '\\'; dst[o++] = (char)c; }
    else if (c < 0x20)         { dst[o++] = ' '; }
    else                       { dst[o++] = (char)c; }
  }
  dst[o] = 0;
}

static bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// 9 个 SCL 脉冲 + STOP：解锁开机时被从机拉低的 SDA（实测本板会出现）
static void i2cRecover() {
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, INPUT_PULLUP);
  delay(2);
  for (int i = 0; i < 9; i++) {
    pinMode(PIN_SCL, OUTPUT); digitalWrite(PIN_SCL, LOW); delayMicroseconds(5);
    pinMode(PIN_SCL, INPUT_PULLUP); delayMicroseconds(5);
  }
  pinMode(PIN_SDA, OUTPUT); digitalWrite(PIN_SDA, LOW); delayMicroseconds(5);
  digitalWrite(PIN_SDA, HIGH); delayMicroseconds(5);
  pinMode(PIN_SDA, INPUT_PULLUP);
  delay(3);
  Serial.printf("[I2C] recovery done, idle SDA=%d SCL=%d\n",
                digitalRead(PIN_SDA), digitalRead(PIN_SCL));
}

static void i2cScan() {
  Serial.println("[I2C] scan:");
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPresent(a)) Serial.printf("  0x%02X\n", a);
  }
}

// 运行期总线恢复：某个器件把 SDA/SCL 拉死时，整条 I2C 会全线超时（OLED 一起黑）。
// 做法与另一个 ESP32 项目的总线恢复一致：Wire.end() → 9 个 SCL 脉冲解锁 → 重新 begin。
static void i2cBusRecover() {
  Wire.end();
  i2cRecover();
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(20);
}

// SHT3x 软复位 0x30A2：把可能卡在周期测量模式的芯片拉回 IDLE，再重新初始化驱动
static bool shtRestart() {
  Wire.beginTransmission(SHT_ADDR_A);
  Wire.write(0x30); Wire.write(0xA2);
  if (Wire.endTransmission() != 0) {
    Wire.beginTransmission(SHT_ADDR_B);
    Wire.write(0x30); Wire.write(0xA2);
    Wire.endTransmission();
  }
  delay(10);
  if (sht.begin(SHT_ADDR_A)) { shtAddr = SHT_ADDR_A; return true; }
  if (sht.begin(SHT_ADDR_B)) { shtAddr = SHT_ADDR_B; return true; }
  shtAddr = 0;
  return false;
}

// 离线后自动重连：原来 shtOk/bhOk 一旦置 false 就再也不会被置回，数据永远停在掉线前
static void sensorRecoverTask() {
  if (shtOk && bhOk) return;
  uint32_t now = millis();
  if (now - lastSensorRetry < SENSOR_RETRY_MS) return;
  lastSensorRetry = now;

  Serial.printf("[I2C] recover attempt (SHT=%d BH=%d)\n", shtOk, bhOk);
  i2cBusRecover();
  if (!shtOk) {
    shtOk = shtRestart();
    if (shtOk) { shtFail = 0; Serial.println("[SHT] recovered"); }
  }
  if (!bhOk) {
    bhOk = lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, BH_ADDR, &Wire);
    if (bhOk) { bhFail = 0; Serial.println("[BH] recovered"); }
  }

  bool wasOled = oledOk;
  oledOk = i2cPresent(OLED_ADDR);
#if USE_OLED
  if (oledOk && !wasOled) {
    u8g2.begin();
    u8g2.sendF("c", 0xA0);   // 本板需 0xA0 纠正左右镜像（见 setup 里的说明）
    Serial.println("[OLED] recovered");
  }
#endif
}

static int readAdcMedian(uint8_t pin) {
  int v[9];
  for (int i = 0; i < 9; i++) {
    v[i] = analogRead(pin);
    delayMicroseconds(150);
  }
  return medianInPlace(v, 9);
}

static float emaUpdate(float prev, float x, float a) {
  return isnan(prev) ? x : a * x + (1.0f - a) * prev;
}

// 整机只用一套时间基准，但**不抢在开机 10 秒就锁定**：
// 等 NTP 对时成功，或最多等 TIME_LOCK_MS（AP 无外网时必然走到这一步）。
// 原实现第一次写历史（第 10 秒）就锁死 uptime，很多路由下 NTP 需要 10s+ 才同步，
// 于是本次上电永远用不上真实时间。
static bool timeBaseLocked = false, useEpoch = false;
static bool timeBaseReady() {
  if (timeBaseLocked) return true;
  if (time(nullptr) > 1600000000L) {
    useEpoch = true;
    timeBaseLocked = true;
    Serial.println("[TIME] base=epoch(NTP)");
  } else if (millis() > TIME_LOCK_MS) {
    useEpoch = false;
    timeBaseLocked = true;
    Serial.println("[TIME] base=uptime (NTP 未同步)");
  }
  return timeBaseLocked;
}
static uint32_t tsNow() {
  if (timeBaseReady()) return useEpoch ? (uint32_t)time(nullptr) : (uint32_t)(millis() / 1000);
  return (uint32_t)(millis() / 1000);   // 锁定前的过渡值
}

// 3.3V 加热下稳态基线低、漂移占比高：裕度取「固定 200」「基线 25%」「6×MAD」三者最大。
// 只靠固定 MIN_DELTA=150 会让低基线时过于灵敏，高基线时又学不到真实的相对变化。
static int dynamicMargin(int base, float mad) {
  int margin = (int)((float)base * TH_REL_PCT);
  if (margin < TH_ABS_MARGIN) margin = TH_ABS_MARGIN;
  int noise = (int)(6.0f * mad);
  if (noise > margin) margin = noise;
  if (margin > TH_MAX_MARGIN) margin = TH_MAX_MARGIN;
  return margin;
}

// 阈值：单路填了正数就固定用；否则走自适应基线。没有基线时用标称值降级，
// 而不是原来的 TH=4000（u 永远 <0.8，等于不报警）。
static int effBaseMq2()   { return baseValid ? baseMq2   : NOMINAL_BASE2; }
static int effBaseMq135() { return baseValid ? baseMq135 : NOMINAL_BASE135; }

static int effThMq2() {
  if (thMq2 > 0) return thMq2;
  if (!baseValid) return NOMINAL_BASE2 + TH_ABS_MARGIN;
  return baseMq2 + dynamicMargin(baseMq2, madMq2);
}
static int effThMq135() {
  if (thMq135 > 0) return thMq135;
  if (!baseValid) return NOMINAL_BASE135 + TH_ABS_MARGIN;
  return baseMq135 + dynamicMargin(baseMq135, madMq135);
}

static const char *resetReasonStr() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "上电";
    case ESP_RST_SW:       return "软件";
    case ESP_RST_PANIC:    return "异常";
    case ESP_RST_INT_WDT:  return "中断看门狗";
    case ESP_RST_TASK_WDT: return "任务看门狗";
    case ESP_RST_BROWNOUT: return "欠压";
    default:               return "其他";
  }
}

static void faultCheck(int raw, uint8_t &bad, bool &fault) {
  if (raw <= 3 || raw >= 4092) {
    if (bad < 30) bad++;
    if (bad >= 8) fault = true;
  } else {
    bad = 0;
    fault = false;
  }
}

// ======================= 配置存取 =======================
static void loadCfg() {
  prefs.begin("envmon", false);
  thMq2       = prefs.getInt("th2", 0);
  thMq135     = prefs.getInt("th135", 0);
  thTempHigh  = prefs.getFloat("tht", 32.0f);
  thTempLow   = prefs.getFloat("thlo", 5.0f);
  thHumHigh   = prefs.getFloat("thh", 80.0f);
  thHumLow    = prefs.getFloat("thlh", 20.0f);
  thLuxLow    = prefs.getFloat("thl", 20.0f);
  adaptive    = prefs.getBool("adapt", true);
  baseMq2     = prefs.getInt("b2", 0);
  baseMq135   = prefs.getInt("b135", 0);
  madMq2      = prefs.getFloat("m2", 0);
  madMq135    = prefs.getFloat("m135", 0);
  baseValid   = prefs.getBool("bok", false);
  savedBaseMq2 = baseMq2;      // 基线慢漂移的落盘参照点
  savedBaseMq135 = baseMq135;
  // WiFi 凭据（首次开机为空字符串 → 只开 AP 等网页配网）
  prefs.getString("ssid", staSsid, sizeof(staSsid));
  prefs.getString("pass", staPass, sizeof(staPass));
  if (!staSsid[0]) staPass[0] = 0;
}

static void saveCfg() {
  prefs.putInt("th2", thMq2);
  prefs.putInt("th135", thMq135);
  prefs.putFloat("tht", thTempHigh);
  prefs.putFloat("thlo", thTempLow);
  prefs.putFloat("thh", thHumHigh);
  prefs.putFloat("thlh", thHumLow);
  prefs.putFloat("thl", thLuxLow);
  prefs.putBool("adapt", adaptive);
  prefs.putInt("b2", baseMq2);
  prefs.putInt("b135", baseMq135);
  prefs.putFloat("m2", madMq2);
  prefs.putFloat("m135", madMq135);
  prefs.putBool("bok", baseValid);
}

// 只写 WiFi 两个键：基线/阈值保存时不必反复重写凭据（NVS 无谓磨损）
static void saveWifiCfg() {
  prefs.putString("ssid", staSsid);
  prefs.putString("pass", staPass);
}

// ======================= 基线学习 =======================
static void saveCfg();

// 重学失败时回滚到上一份可用基线（原来是直接退回标称值，检测能力被白白丢掉）
static void baseRollback(const char *why) {
  if (bkValid) {
    baseMq2 = bkBaseMq2; baseMq135 = bkBaseMq135;
    madMq2 = bkMadMq2;   madMq135 = bkMadMq135;
    baseValid = true;
    saveCfg();
    Serial.printf("[BASE] relearn failed (%s) -> rollback base=%d/%d th=%d/%d\n",
                  why, baseMq2, baseMq135, effThMq2(), effThMq135());
  } else {
    baseValid = false;
    Serial.printf("[BASE] relearn failed (%s), no previous baseline\n", why);
  }
}

static void startLearning() {
  // 动手之前先把当前可用基线存一份
  if (baseValid) {
    bkBaseMq2 = baseMq2; bkBaseMq135 = baseMq135;
    bkMadMq2 = madMq2;   bkMadMq135 = madMq135;
    bkValid = true;
  }
  learning = true;
  baseValid = false;
  learnN = 0;
  learnRetry = 0;
  learnStart = millis();
  lastLearnSample = 0;
  // 清空趋势滑窗：否则学习期冻结的旧点会在恢复瞬间和新基线错配，误报一次"快速上升"
  trendN2 = 0; trendIdx2 = 0;
  trendN135 = 0; trendIdx135 = 0;
  trend2 = trend135 = trend = false;
  risePendingLv = 0; riseCnt = 0;
  Serial.println("[BASE] learning start");
}

static void finishLearning() {
  learning = false;
  if (learnN < 10) {
    lastLearnFail = millis();
    baseRollback("too few samples");
    return;
  }

  int a2[LEARN_SAMPLES], a135[LEARN_SAMPLES];
  memcpy(a2, learnBuf2, sizeof(int) * learnN);
  memcpy(a135, learnBuf135, sizeof(int) * learnN);
  baseMq2 = medianInPlace(a2, learnN);
  madMq2 = madFrom(learnBuf2, learnN, baseMq2);
  baseMq135 = medianInPlace(a135, learnN);
  madMq135 = madFrom(learnBuf135, learnN, baseMq135);

  if (baseMq2 < 20 || baseMq2 > 3900 || baseMq135 < 20 || baseMq135 > 3900) {
    lastLearnFail = millis();
    Serial.printf("[BASE] invalid: %d / %d\n", baseMq2, baseMq135);
    baseRollback("invalid values");
  } else {
    baseValid = true;
    bkBaseMq2 = baseMq2; bkBaseMq135 = baseMq135;
    bkMadMq2 = madMq2;   bkMadMq135 = madMq135;
    bkValid = true;
    saveCfg();
    savedBaseMq2 = baseMq2; savedBaseMq135 = baseMq135;
    lastBaseSaveMs = millis();
    Serial.printf("[BASE] base=%d/%d mad=%.1f/%.1f th=%d/%d\n",
                  baseMq2, baseMq135, madMq2, madMq135, effThMq2(), effThMq135());
  }
}

static void learnTask() {
  if (!learning) return;
  uint32_t now = millis();
  if (now - lastLearnSample >= 500) {
    lastLearnSample = now;
    if (learnN < LEARN_SAMPLES) {
      learnBuf2[learnN] = readAdcMedian(PIN_MQ2);
      learnBuf135[learnN] = readAdcMedian(PIN_MQ135);
      learnN++;
    }
    curMq2 = learnBuf2[learnN > 0 ? learnN - 1 : 0];
    curMq135 = learnBuf135[learnN > 0 ? learnN - 1 : 0];
  }
  if (now - learnStart >= LEARN_MS || learnN >= LEARN_SAMPLES) finishLearning();
}

static void baseRetryTask() {
  if (baseValid || learning || learnRetry >= 3) return;
  if (warmup || pendingLearn) return;          // 预热/待学阶段不抢跑
  if (millis() - lastLearnFail < 10000) return;
  learnRetry++;
  startLearning();
}

// ======================= 预热与基线自适应 =======================
// 3.3V 加热冷启动时读数会从高位持续回落（实测 1150→815），这一段的基线没有意义。
// 预热期只显示读数，气体分级与声光全部屏蔽；温湿度与硬件故障检测照常工作。

static bool warmWindowStable(const int *h) {
  if (warmN < WARMUP_WIN) return false;
  int mn = h[warmIdx], mx = h[warmIdx];
  for (int i = 0; i < WARMUP_WIN; i++) {
    int v = h[(warmIdx + i) % WARMUP_WIN];
    if (v < mn) mn = v;
    if (v > mx) mx = v;
  }
  int first3 = 0, last3 = 0;
  for (int i = 0; i < 3; i++) {
    first3 += h[(warmIdx + i) % WARMUP_WIN];
    last3  += h[(warmIdx + WARMUP_WIN - 3 + i) % WARMUP_WIN];
  }
  // 峰峰值小 = 波动小；首尾均值没有明显净下降 = 不再单调降温
  return (mx - mn) <= WARMUP_RANGE_MAX &&
         (last3 - first3) >= -(3 * WARMUP_NETDROP_MAX);
}

static void warmupFinish(const char *why) {
  warmup = false;
  warmupEndMs = millis();
  uint32_t secs = (warmupEndMs - warmupStart) / 1000;
  Serial.printf("[WARMUP] end (%s) after %lus  MQ2=%d MQ135=%d\n",
                why, (unsigned long)secs, curMq2, curMq135);
  risePendingLv = 0; riseCnt = 0;
  if (pendingLearn) {          // 无基线：读数走平后才允许学，避免学到虚高值
    pendingLearn = false;
    startLearning();
  }
}

static void warmupBegin() {
  warmup = true;
  warmupStart = millis();
  warmupEndMs = 0;
  warmN = warmIdx = 0;
  warmStable = 0;
  Serial.printf("[WARMUP] cold start: %lus max, gas alarms muted\n",
                (unsigned long)(WARMUP_MAX_MS / 1000));
}

// 每秒调用：喂窗口、判稳、超时兜底
static void warmupStep(uint32_t now) {
  if (!warmup) return;
  // 用 EMA 判稳：原始中位值偶发抖动十几个字很常见，喂 raw 会让 warmStable 反复清零，
  // 冷启动几乎每次都跑满 120s 超时
  warmHist2[warmIdx]   = isnan(emaMq2)   ? rawMq2   : (int)emaMq2;
  warmHist135[warmIdx] = isnan(emaMq135) ? rawMq135 : (int)emaMq135;
  warmIdx = (warmIdx + 1) % WARMUP_WIN;
  if (warmN < WARMUP_WIN) warmN++;

  // 单路故障时不把它算进判稳，否则永远退不出预热
  bool stable;
  if (mq2Fault)        stable = warmWindowStable(warmHist135);
  else if (mq135Fault) stable = warmWindowStable(warmHist2);
  else                 stable = warmWindowStable(warmHist2) && warmWindowStable(warmHist135);

  if (stable) { if (warmStable < 255) warmStable++; }
  else warmStable = 0;

  if (warmStable >= WARMUP_STABLE_N) { warmupFinish("readings stable"); return; }
  if (now - warmupStart >= WARMUP_MAX_MS) warmupFinish("timeout");
}

// EMA 5s 对比：判断读数是否仍在回落（刚出预热期时用来锁住 2/3 级）
static void emaHistPush() {
  emaHist2[emaIdx] = emaMq2;
  emaHist135[emaIdx] = emaMq135;
  emaIdx = (emaIdx + 1) % 5;
  if (emaN < 5) emaN++;
}

static bool emaDescending(const float *hist, float cur) {
  if (emaN < 5 || isnan(hist[emaIdx]) || isnan(cur)) return false;
  return cur < hist[emaIdx] - 3.0f;
}

// 运行期基线慢速向下收敛：环境正常（LV=0、无上升趋势）且读数持续低于基线时，
// 每分钟最多下调 10 counts。只降不升，避免把真实缓慢泄漏吞进基线。
static void baselineDriftTask(uint32_t now) {
  if (now - lastDriftMs < DRIFT_PERIOD_MS) return;
  lastDriftMs = now;

  if (!baseValid || learning || warmup || curLevel != 0 || trend) {
    driftLow2 = driftLow135 = false;
    return;
  }
  bool low2   = !mq2Fault   && curMq2   > 50 && curMq2   < baseMq2   - DRIFT_DEADBAND;
  bool low135 = !mq135Fault && curMq135 > 50 && curMq135 < baseMq135 - DRIFT_DEADBAND;
  bool move2   = low2   && driftLow2;      // 连续两个检查周期（约 2 分钟）都偏低
  bool move135 = low135 && driftLow135;
  driftLow2 = low2; driftLow135 = low135;

  int old2 = baseMq2, old135 = baseMq135;
  if (move2) {
    int step = (baseMq2 - curMq2) / 20;
    if (step < 1) step = 1;
    if (step > DRIFT_MAX_STEP) step = DRIFT_MAX_STEP;
    baseMq2 -= step;
  }
  if (move135) {
    int step = (baseMq135 - curMq135) / 20;
    if (step < 1) step = 1;
    if (step > DRIFT_MAX_STEP) step = DRIFT_MAX_STEP;
    baseMq135 -= step;
  }
  if (baseMq2 == old2 && baseMq135 == old135) return;

  // 回滚快照跟着走，避免以后重学失败回滚到过期基线
  if (bkValid) {
    bkBaseMq2 = baseMq2; bkBaseMq135 = baseMq135;
    bkMadMq2 = madMq2;   bkMadMq135 = madMq135;
  }
  // 累计变化够大且距上次落盘 ≥10 分钟才写 NVS，控制 Flash 磨损
  bool far = abs(baseMq2 - savedBaseMq2) >= DRIFT_SAVE_DELTA ||
             abs(baseMq135 - savedBaseMq135) >= DRIFT_SAVE_DELTA;
  if (far && now - lastBaseSaveMs >= DRIFT_SAVE_MIN_MS) {
    saveCfg();
    savedBaseMq2 = baseMq2; savedBaseMq135 = baseMq135;
    lastBaseSaveMs = now;
    Serial.printf("[BASE] drift saved base=%d/%d th=%d/%d\n",
                  baseMq2, baseMq135, effThMq2(), effThMq135());
  }
}

// NVS 基线若明显高于当前读数（>25%）且持续 15s，说明是 3.3V 冷机时学歪的。
// 只在读数更低时触发，方向是“降”，不会把污染环境学成基线。
static void autoRelearnTask(uint32_t now) {
  if (autoRelearnDone || !baseValid || learning || warmup) { lowBaseSince = 0; return; }
  // 读数接近 0 时不能拿来重学（多为悬空/掉线前兆），加一个物理下限
  bool tooHigh = (!mq2Fault && !isnan(emaMq2) && emaMq2 > 100 &&
                  emaMq2 < (float)baseMq2 * (1.0f - AUTO_RELEARN_PCT)) ||
                 (!mq135Fault && !isnan(emaMq135) && emaMq135 > 80 &&
                  emaMq135 < (float)baseMq135 * (1.0f - AUTO_RELEARN_PCT));
  if (!tooHigh) { lowBaseSince = 0; return; }
  if (!lowBaseSince) { lowBaseSince = now; return; }
  if (now - lowBaseSince < AUTO_RELEARN_MS) return;
  autoRelearnDone = true;
  lowBaseSince = 0;
  Serial.printf("[BASE] stored too high base=%d/%d now=%d/%d -> relearn once\n",
                baseMq2, baseMq135, curMq2, curMq135);
  startLearning();
}

// ======================= 判断 =======================
static uint8_t levelMq(int val, int base, int th) {
  if (th <= base + 1) return 0;
  float u = (float)(val - base) / (float)(th - base);
  if (u >= LV3_RATIO) return 3;
  if (u >= LV2_RATIO) return 2;
  if (u >= LV1_RATIO) return 1;
  return 0;
}

static uint8_t levelTemp(float t) {
  if (isnan(t)) return 0;
  if (t >= thTempHigh + 5.0f) return 3;
  if (t >= thTempHigh) return 2;
  if (t >= thTempHigh - 2.0f) return 1;
  if (t <= thTempLow - 5.0f) return 3;
  if (t <= thTempLow) return 2;
  if (t <= thTempLow + 2.0f) return 1;
  return 0;
}

static uint8_t levelHum(float h) {
  if (isnan(h)) return 0;
  if (h >= thHumHigh + 10.0f) return 3;
  if (h >= thHumHigh) return 2;
  if (h >= thHumHigh - 5.0f) return 1;
  if (h <= thHumLow - 10.0f) return 3;
  if (h <= thHumLow) return 2;
  if (h <= thHumLow + 5.0f) return 1;
  return 0;
}

static bool trendCalc(int *buf, uint8_t &idx, uint8_t &n, int v, int base, float mad, bool enable) {
  buf[idx] = v;
  idx = (idx + 1) % 10;
  if (n < 10) n++;
  if (!enable || n < 10 || !baseValid) return false;
  int oldest = buf[idx];
  int newest = buf[(idx + 9) % 10];
  int slope = (newest - oldest) / 9;
  return (slope > TREND_SLOPE) && (v > base + (int)(2.0f * mad + 20));
}

// 两路各自一条滑窗；学习期不喂数据（原来学习期的原始值会搅乱滑窗）
static void updateTrend() {
  if (warmup) { trend2 = trend135 = trend = false; return; }   // 预热期不参与趋势/扣分
  trend2   = trendCalc(trendBuf2,   trendIdx2,   trendN2,   curMq2,   baseMq2,   madMq2,   !mq2Fault);
  trend135 = trendCalc(trendBuf135, trendIdx135, trendN135, curMq135, baseMq135, madMq135, !mq135Fault);
  trend = trend2 || trend135;
}

static void decide() {
  uint8_t lv2, lv135, lvt, lvh;
  // 预热期只屏蔽气体通道；温湿度/故障照常分级（蜂鸣器在 outputTask 单独静音）
  if (learning || warmup || mq2Fault) lv2 = 0; else lv2 = levelMq(curMq2, effBaseMq2(), effThMq2());
  if (learning || warmup || mq135Fault) lv135 = 0; else lv135 = levelMq(curMq135, effBaseMq135(), effThMq135());
  lvt = levelTemp(curT);
  lvh = levelHum(curH);
  // 光照只做提示（B 方案）：不增加 lv、不扣分、不触发声光
  luxLow = (!isnan(curLux) && thLuxLow > 0 && curLux < thLuxLow);

  // 刚出预热期读数仍在回落：只允许 1 级提示，不升级到 2/3 级长鸣
  if (warmupEndMs && millis() - warmupEndMs < POST_WARMUP_MS && !learning) {
    if (lv2 > 1 && emaDescending(emaHist2, emaMq2)) lv2 = 1;
    if (lv135 > 1 && emaDescending(emaHist135, emaMq135)) lv135 = 1;
  }

  uint8_t raw = lv2;
  if (lv135 > raw) raw = lv135;
  if (lvt > raw) raw = lvt;
  if (lvh > raw) raw = lvh;

  // 上升确认：连续 RISE_CONFIRM_N 秒 raw > curLevel 才升级，期间取见过的最高等级。
  // 原来按"同一目标等级连续"计数，浓度 1→2→3 逐级爬升时会被反复重置成 1。
  if (raw > curLevel) {
    if (riseCnt < 255) riseCnt++;
    if (raw > risePendingLv) risePendingLv = raw;
    if (riseCnt >= RISE_CONFIRM_N) {
      curLevel = risePendingLv;
      levelHold = 0;
      risePendingLv = 0; riseCnt = 0;
    }
  } else if (raw < curLevel) {
    risePendingLv = 0; riseCnt = 0;
    if (++levelHold >= HYST_SAMPLES) { curLevel = raw; levelHold = 0; }
  } else {
    levelHold = 0; risePendingLv = 0; riseCnt = 0;
  }

  char r[192] = "";
  if (warmup)       strncat(r, "传感器预热中 ", sizeof(r) - strlen(r) - 1);
  if (mq2Fault)     strncat(r, "MQ-2传感器异常 ", sizeof(r) - strlen(r) - 1);
  if (mq135Fault)   strncat(r, "MQ-135传感器异常 ", sizeof(r) - strlen(r) - 1);
  if (!shtOk)       strncat(r, "SHT30离线 ", sizeof(r) - strlen(r) - 1);
  if (!bhOk)        strncat(r, "BH1750离线 ", sizeof(r) - strlen(r) - 1);
  if (!warmup && lv2 >= 1)     strncat(r, "MQ-2可燃气体 ", sizeof(r) - strlen(r) - 1);
  if (!warmup && lv135 >= 1)   strncat(r, "MQ-135空气质量 ", sizeof(r) - strlen(r) - 1);
  if (lvt >= 1)     strncat(r, "温度异常 ", sizeof(r) - strlen(r) - 1);
  if (lvh >= 1)     strncat(r, "湿度异常 ", sizeof(r) - strlen(r) - 1);
  if (!warmup && trend2)       strncat(r, "MQ-2浓度快速上升 ", sizeof(r) - strlen(r) - 1);
  if (!warmup && trend135)     strncat(r, "MQ-135浓度快速上升 ", sizeof(r) - strlen(r) - 1);
  if (r[0] == 0)    strcpy(r, "环境正常");
  copyUtf8Trunc(reason, sizeof(reason), r);

  // 传感器离线/故障、没有可用基线时，检测能力下降，评分要跟着掉。
  // 否则页面横幅写"传感器异常 / SHT30 离线"，旁边的评分却还是满分 100，自相矛盾。
  int pen = 0;
  if (!shtOk)     pen += 10;
  if (!bhOk)      pen += 5;
  if (mq2Fault)   pen += 15;
  if (mq135Fault) pen += 10;
  if (!baseValid) pen += 5;

  curScore = 100 - (int)curLevel * 21 - (trend ? 5 : 0) - pen;
  if (curScore < 5) curScore = 5;
  if (curScore > 100) curScore = 100;

  uint32_t now = millis();

  // 分级/趋势变化打点：用于精确测“放气→报警”的响应时间
  if (curLevel != lastLevel) {
    Serial.printf("[LEVEL] t=%lu ms  %u -> %u  MQ2=%d MQ135=%d T=%.1f H=%.0f LUX=%.0f SCORE=%d%s  %s\n",
                  (unsigned long)now, lastLevel, curLevel, curMq2, curMq135,
                  isnan(curT) ? 0 : curT, isnan(curH) ? 0 : curH,
                  isnan(curLux) ? 0 : curLux, curScore, trend ? " TREND" : "", reason);
    lastLevel = curLevel;
  }
  if (trend && !lastTrend) {
    Serial.printf("[TREND] t=%lu ms  ON   MQ2=%d MQ135=%d LV=%u\n",
                  (unsigned long)now, curMq2, curMq135, curLevel);
  } else if (!trend && lastTrend) {
    Serial.printf("[TREND] t=%lu ms  OFF  MQ2=%d MQ135=%d LV=%u\n",
                  (unsigned long)now, curMq2, curMq135, curLevel);
  }
  lastTrend = trend;

  if (curLevel >= 2 && activeLog < 0) {
    LogEntry &e = logs[logHead];
    e.t = tsNow();
    e.dur = 0;
    e.lv = curLevel;
    copyUtf8Trunc(e.reason, sizeof(e.reason), reason);
    activeLog = logHead;
    activeStart = now;
    logHead = (logHead + 1) % 12;
    if (logCount < 12) logCount++;
    alarmCount++;
  } else if (curLevel < 2 && activeLog >= 0) {
    logs[activeLog].dur = (now - activeStart) / 1000;
    activeLog = -1;
  } else if (curLevel >= 2 && activeLog >= 0) {
    logs[activeLog].lv = curLevel;
  }
}

// ======================= 输出 =======================
static void outputTask() {
  uint32_t now = millis();
  if (now - lastOut < 20) return;
  lastOut = now;
  bool on = false;
  if (now < silenceUntil || warmup) on = false;   // 预热期只静音声光，不屏蔽温湿度分级
  else if (curLevel >= 3) on = true;
  else if (curLevel == 2) on = (now % 800 < 150);
  else if (curLevel == 1) on = (now % 3000 < 120);
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
  digitalWrite(PIN_LED, on ? HIGH : LOW);
#if USE_ONBOARD_LED
  digitalWrite(PIN_LED_ONBOARD, (now % 2000 < 40) ? HIGH : LOW);
#endif
}

static void oledTask() {
#if USE_OLED
  if (!oledOk) return;
  uint32_t now = millis();
  if (now - lastOled < 500) return;
  lastOled = now;

  char sT[8], sH[8], sL[8];
  if (isnan(curT))   strcpy(sT, "--");   else snprintf(sT, sizeof(sT), "%.1f", curT);
  if (isnan(curH))   strcpy(sH, "--");   else snprintf(sH, sizeof(sH), "%.0f", curH);
  if (isnan(curLux)) strcpy(sL, "--");   else snprintf(sL, sizeof(sL), "%.0f", curLux);

  char l1[28], l2[28], l3[28], l4[28];
  snprintf(l1, sizeof(l1), "T%sC H%s%% L%s", sT, sH, sL);
  snprintf(l2, sizeof(l2), "MQ2 %d MQ135 %d", curMq2, curMq135);
  if (warmup) {
    int pct = (int)((now - warmupStart) * 100UL / WARMUP_MAX_MS);
    if (pct > 100) pct = 100;
    snprintf(l3, sizeof(l3), "WARM %d%% S%d", pct, curScore);
  } else {
    snprintf(l3, sizeof(l3), "LV %u SCORE %d%s", curLevel, curScore, trend ? " T" : "");
  }
  // 第 4 行：优先报传感器离线，其次才是 IP（U8g2 6x10 无中文字模，必须用 ASCII）
  if (!shtOk && !bhOk)      snprintf(l4, sizeof(l4), "SHT/BH OFFLINE");
  else if (!shtOk)          snprintf(l4, sizeof(l4), "SHT30 OFFLINE");
  else if (!bhOk)           snprintf(l4, sizeof(l4), "BH1750 OFFLINE");
  else                      snprintf(l4, sizeof(l4), "%s %s", staOk ? "STA" : "AP", ipBuf);

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 10, l1);
  u8g2.drawStr(0, 22, l2);
  u8g2.setFont(u8g2_font_7x14B_tf);
  u8g2.drawStr(0, 40, l3);
  u8g2.setFont(u8g2_font_6x10_tf);

  if (learning) {
    // 学习期：进度条 42..50 + 底部百分比文字，并跳过第 4 行 IP。
    // 原来条在 48..56、文字基线 58（占 50..58），两层直接叠死。
    int pct = (int)((millis() - learnStart) * 100UL / LEARN_MS);
    if (pct > 100) pct = 100;
    u8g2.drawFrame(0, 42, 128, 8);
    u8g2.drawBox(0, 42, 128 * pct / 100, 8);
    char pb[16];
    snprintf(pb, sizeof(pb), "LEARN %d%%", pct);
    u8g2.drawStr(0, 62, pb);
  } else {
    u8g2.drawStr(0, 58, l4);
  }
  u8g2.sendBuffer();
#endif
}

static void histTask() {
  uint32_t now = millis();
  if (now - lastHist < HIST_MS) return;
  // 时间基准没确认前先不写点：宁可少记头 1~2 个点，也不要让 CSV 前半段 uptime、后半段 epoch
  if (!timeBaseReady()) return;
  lastHist = now;
  Point &p = hist[histHead];
  p.t = tsNow();
  p.mq2 = (int16_t)curMq2;
  p.mq135 = (int16_t)curMq135;
  p.lux = (uint16_t)(isnan(curLux) ? 0 : (curLux > 65000 ? 65000 : curLux));
  p.t10 = (int16_t)(isnan(curT) ? 0 : curT * 10);
  p.h10 = (int16_t)(isnan(curH) ? 0 : curH * 10);
  p.lv = curLevel;
  histHead = (histHead + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;
}

// ======================= 采样 =======================
static void sampleTask() {
  uint32_t now = millis();
  if (now - lastSample < SAMPLE_MS) return;
  lastSample = now;

  rawMq2 = readAdcMedian(PIN_MQ2);
  rawMq135 = readAdcMedian(PIN_MQ135);
  faultCheck(rawMq2, mq2Bad, mq2Fault);
  faultCheck(rawMq135, mq135Bad, mq135Fault);

  emaMq2 = emaUpdate(emaMq2, (float)rawMq2, 0.25f);
  emaMq135 = emaUpdate(emaMq135, (float)rawMq135, 0.25f);
  if (!learning) {
    curMq2 = (int)emaMq2;
    curMq135 = (int)emaMq135;
  }

  if (shtOk) {
    float t = sht.readTemperature();
    float h = sht.readHumidity();
    if (isnan(t) || isnan(h)) {
      if (++shtFail >= SHT_FAIL_LIMIT) {
        shtOk = false;
        curT = NAN; curH = NAN;                          // 关键：不再让旧值继续参与温湿度判断
        lastSensorRetry = millis() - SENSOR_RETRY_MS;     // 立刻触发一次总线恢复
        Serial.println("[SHT] lost -> value invalidated, retrying");
      }
    } else {
      shtFail = 0;
      curT = t; curH = h;
    }
  }
  if (bhOk) {
    float l = lightMeter.readLightLevel();
    if (l >= 0) { curLux = l; bhFail = 0; }
    else if (++bhFail >= BH_FAIL_LIMIT) {
      bhOk = false;
      curLux = NAN;
      lastSensorRetry = millis() - SENSOR_RETRY_MS;
      Serial.println("[BH] lost -> value invalidated, retrying");
    }
  }
#if USE_DHT
  {
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) { curT = t; curH = h; }
  }
#endif

  warmupStep(now);        // 预热判稳/超时；退出时可能启动延迟学习
  emaHistPush();          // 5s 前的 EMA，供下降期抑制使用
  if (!learning) updateTrend();
  decide();
  autoRelearnTask(now);
  baselineDriftTask(now);
}

// ======================= 网络 =======================
static const char *wifiPhaseStr() {
  switch (wifiPhase) {
    case WifiPhase::ONLINE:     return "online";
    case WifiPhase::CONNECTING: return "connecting";
    case WifiPhase::SCANNING:   return "scanning";
    default:                    return "offline";
  }
}

static const char *wifiOpStr() {
  switch (wifiOp) {
    case WifiOp::SWITCHING: return "switching";
    case WifiOp::OK:        return "ok";
    case WifiOp::FAIL:      return "fail";
    default:                return "none";
  }
}

static bool connBusy() { return connStep != ConnStep::IDLE; }

// STA 掉线后 ipBuf 必须立刻回到 AP 地址，否则网页仍在展示一个已经不存在的 IP
static void applyIpBuf() {
  staOk = (WiFi.status() == WL_CONNECTED);
  if (staOk) snprintf(ipBuf, sizeof(ipBuf), "%s", WiFi.localIP().toString().c_str());
  else       snprintf(ipBuf, sizeof(ipBuf), "%s", WiFi.softAPIP().toString().c_str());
}

static void connStart(const char *ssid, const char *pass, uint32_t timeoutMs,
                      bool saveOnOk, bool doScan) {
  snprintf(connSsid, sizeof(connSsid), "%s", ssid ? ssid : "");
  snprintf(connPass, sizeof(connPass), "%s", pass ? pass : "");
  connSave = saveOnOk;
  connT0 = millis();
  connTimeoutMs = timeoutMs;
  dropSinceMs = 0;
  retryAtMs = 0;

  // 候选连接失败后 SDK 自动重连仍在锤，此时直接扫描/begin 会报
  // "sta is connecting, cannot set config" 并卡死；先断开、把重连权收回状态机
  WiFi.disconnect(false, false);
  WiFi.setAutoReconnect(false);
  WiFi.mode(WIFI_AP_STA);            // 自愈/换网过程中 AP 不能被关掉
  WiFi.setSleep(false);              // 关 modem 省电，防手机热点空闲掉线

  if (doScan && connSsid[0]) {
    WiFi.scanNetworks(true);         // 异步扫描：定位目标 AP（同名双频取最强 BSSID）
    connStep = ConnStep::SCANNING;
    wifiPhase = WifiPhase::SCANNING;
    snprintf(netMsg, sizeof(netMsg), "扫描 %s...", connSsid);
  } else {
    // 盲连：开机重试/自愈时用，不碰 WiFi 扫描结果，避免与网页 /api/scan 抢同一份结果
    WiFi.begin(connSsid, connPass);
    connT0 = millis();
    connStep = ConnStep::CONNECTING;
    wifiPhase = WifiPhase::CONNECTING;
    snprintf(netMsg, sizeof(netMsg), "连接 %s...", connSsid);
  }

  if (connSave) {                     // 网页换网：前端据此轮询结果
    wifiOp = WifiOp::SWITCHING;
    snprintf(wifiOpSsid, sizeof(wifiOpSsid), "%s", connSsid);
  }
}

static void connFinish(bool ok) {
  connStep = ConnStep::IDLE;
  if (ok) {
    wifiPhase = WifiPhase::ONLINE;
    netWasUp = true;
    snprintf(netMsg, sizeof(netMsg), "已连接 %s", connSsid);
    if (connSave) {                   // 验证成功才提交 NVS
      snprintf(staSsid, sizeof(staSsid), "%s", connSsid);
      snprintf(staPass, sizeof(staPass), "%s", connPass);
      saveWifiCfg();
      wifiOp = WifiOp::OK;
    }
    applyIpBuf();
    Serial.printf("[WIFI] STA online ssid=%s ip=%s rssi=%d\n", connSsid,
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
    return;
  }

  wifiPhase = WifiPhase::OFFLINE;
  applyIpBuf();
  Serial.printf("[WIFI] connect %s failed status=%d\n", connSsid, WiFi.status());
  if (connSave) {
    // 候选凭据没有写进 NVS，旧配置完好；5s 后回连原网络
    wifiOp = WifiOp::FAIL;
    snprintf(netMsg, sizeof(netMsg), "连接 %s 失败，已保留原配置", connSsid);
    if (staSsid[0]) retryAtMs = millis() + 5000;
  } else {
    snprintf(netMsg, sizeof(netMsg), "连接 %s 失败，稍后重试", connSsid);
    if (staSsid[0]) retryAtMs = millis() + (netWasUp ? 30000 : 60000);
  }
}

static void connTick() {
  uint32_t now = millis();

  if (connStep == ConnStep::IDLE) {
    if (wifiPhase == WifiPhase::ONLINE) {
      // 运行期自愈：失联先给 SDK 10s 宽限，仍不回来就主动重连
      if (WiFi.status() == WL_CONNECTED) {
        dropSinceMs = 0;
        applyIpBuf();
      } else if (!dropSinceMs) {
        dropSinceMs = now;
        snprintf(netMsg, sizeof(netMsg), "连接中断，10s 后重连");
      } else if (now - dropSinceMs >= 10000) {
        dropSinceMs = 0;
        Serial.println("[WIFI] ONLINE lost 10s, reconnect");
        connStart(staSsid, staPass, 10000, false, false);
      }
      return;
    }
    // OFFLINE：按退避时间点重试已保存网络（未配置时不动，避免无谓扫描耗电）
    if (retryAtMs && (int32_t)(now - retryAtMs) >= 0 && staSsid[0]) {
      retryAtMs = 0;
      connStart(staSsid, staPass, 10000, false, false);
    }
    return;
  }

  if (connStep == ConnStep::SCANNING) {
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING && now - connT0 < 12000) return;   // 扫描中（12s 上限）
    if (n < 0) n = 0;
    int best = -1;
    for (int i = 0; i < n; i++) {
      if (WiFi.SSID(i) == connSsid &&
          (best < 0 || (int)WiFi.RSSI(i) > (int)WiFi.RSSI(best))) best = i;
    }
    if (best >= 0) {
      Serial.printf("[WIFI] target %s ch=%d rssi=%d\n",
                    connSsid, (int)WiFi.channel(best), (int)WiFi.RSSI(best));
      WiFi.begin(connSsid, connPass, WiFi.channel(best), WiFi.BSSID(best));
    } else {
      Serial.printf("[WIFI] %s not in scan (%d nets), blind connect\n", connSsid, n);
      WiFi.begin(connSsid, connPass);
    }
    WiFi.scanDelete();
    connT0 = now;                     // 连接超时从 begin 起算
    connStep = ConnStep::CONNECTING;
    wifiPhase = WifiPhase::CONNECTING;
    snprintf(netMsg, sizeof(netMsg), "连接 %s...", connSsid);
    return;
  }

  if (connStep == ConnStep::CONNECTING) {
    if (WiFi.status() == WL_CONNECTED) { connFinish(true); return; }
    if (now - connT0 >= connTimeoutMs) connFinish(false);
  }
}

// 网页 /api/scan 用：返回 true=仍在扫描；false=完成且结果已写入 list（JSON 数组片段）
// 按 SSID 去重：同一网络多个 AP（校园网/Mesh）只保留最强 RSSI。
// 原来按 BSSID 原始顺序截前 15 条，一个多节点网络就能占满名单，目标网络根本进不了下拉框。
static bool scanCollect(String &list) {
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) return true;
  if (n == WIFI_SCAN_FAILED) { WiFi.scanNetworks(true); return true; }   // 首次调用：触发
  if (n < 0) n = 0;

  const int MAX_NET = 20;                 // 去重后的网络数上限（不是 AP 数）
  static char ssid[MAX_NET][33];
  static int  rssi[MAX_NET];
  static bool open[MAX_NET];
  int cnt = 0;

  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (!s.length()) continue;            // 隐藏网络在下拉里无意义
    int q = (int)WiFi.RSSI(i);
    bool op = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);
    int k = -1;
    for (int j = 0; j < cnt; j++) {
      if (s == ssid[j]) { k = j; break; }
    }
    if (k >= 0) {                         // 同名 AP：只更新更强的那份
      if (q > rssi[k]) { rssi[k] = q; open[k] = op; }
      continue;
    }
    if (cnt >= MAX_NET) continue;
    snprintf(ssid[cnt], sizeof(ssid[cnt]), "%s", s.c_str());
    rssi[cnt] = q;
    open[cnt] = op;
    cnt++;
  }

  // 按 RSSI 从强到弱输出，不依赖 SDK 的排序保证（插入排序，n<=20）
  for (int a = 1; a < cnt; a++) {
    for (int b = a; b > 0 && rssi[b] > rssi[b - 1]; b--) {
      int tq = rssi[b]; rssi[b] = rssi[b - 1]; rssi[b - 1] = tq;
      bool to = open[b]; open[b] = open[b - 1]; open[b - 1] = to;
      char ts[33];
      memcpy(ts, ssid[b], sizeof(ts));
      memcpy(ssid[b], ssid[b - 1], sizeof(ts));
      memcpy(ssid[b - 1], ts, sizeof(ts));
    }
  }

  list = "";
  for (int i = 0; i < cnt; i++) {
    if (i) list += ',';
    list += "{\"s\":\"";
    for (const char *p = ssid[i]; *p; p++) {   // SSID 可含引号/反斜杠，必须转义
      char c = *p;
      if (c == '"' || c == '\\') { list += '\\'; list += c; }
      else if ((uint8_t)c >= 0x20) list += c;
    }
    list += "\",\"q\":";
    list += rssi[i];
    list += ",\"open\":";
    list += open[i] ? "1" : "0";
    list += '}';
  }
  WiFi.scanDelete();
  return false;
}

static void startNet() {
  WiFi.persistent(false);          // 凭据由 Preferences("envmon") 管理，不用 SDK 的 NVS 布局
  WiFi.setHostname(MDNS_NAME);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASS, 6, 0, 4);
  WiFi.setSleep(false);
  Serial.printf("[NET] AP %s (%s)\n", WiFi.softAPIP().toString().c_str(), AP_SSID);
  if (staSsid[0]) {
    Serial.printf("[NET] STA saved=%s, connecting...\n", staSsid);
    connStart(staSsid, staPass, 15000, false, true);   // 非阻塞：采样/报警不等联网
  } else {
    wifiPhase = WifiPhase::OFFLINE;
    snprintf(netMsg, sizeof(netMsg), "未配置WiFi，请连热点后在网页配置");
    Serial.println("[NET] STA 未配置，仅 AP");
  }
}

static void netTask() {
  uint32_t now = millis();
  if (now - lastNet < 5000) return;
  lastNet = now;
  applyIpBuf();
}

// ======================= Web =======================
static void noCache() {
  server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
}

static void handleData() {
  float t = isnan(curT) ? 0 : curT;
  float h = isnan(curH) ? 0 : curH;
  float lx = isnan(curLux) ? 0 : curLux;
  float v2 = (float)rawMq2 * 3.3f / 4095.0f * DIV_RATIO;
  float v135 = (float)rawMq135 * 3.3f / 4095.0f * DIV_RATIO;
  float u2 = baseMq2 > 0 ? (float)curMq2 / (float)baseMq2 : 0;
  float u135 = baseMq135 > 0 ? (float)curMq135 / (float)baseMq135 : 0;
  int pct = learning ? (int)((millis() - learnStart) * 100UL / LEARN_MS) : 100;
  if (pct > 100) pct = 100;
  int wpct = 0;
  if (warmup) {
    wpct = (int)((millis() - warmupStart) * 100UL / WARMUP_MAX_MS);
    if (wpct > 100) wpct = 100;
  }

  // SSID/提示语都可能含引号或中文，拼 JSON 前统一转义
  char apBuf[16], ipNow[16], ssidE[80], opSsidE[80], msgE[210];
  snprintf(apBuf, sizeof(apBuf), "%s", WiFi.softAPIP().toString().c_str());
  // 以查询时刻的链路状态为准：掉线宽限期内 wifiPhase 还是 ONLINE，
  // 但 ipBuf 可能已被 netTask 改成热点地址，直接回会显示 "MyCampus · 192.168.4.1"
  bool staNow = (WiFi.status() == WL_CONNECTED);
  snprintf(ipNow, sizeof(ipNow), "%s",
           staNow ? WiFi.localIP().toString().c_str() : WiFi.softAPIP().toString().c_str());
  jsonEsc(ssidE, sizeof(ssidE), staSsid);
  jsonEsc(opSsidE, sizeof(opSsidE), wifiOpSsid);
  jsonEsc(msgE, sizeof(msgE), netMsg);

  char j[1440];
  snprintf(j, sizeof(j),
    "{\"t\":%.1f,\"h\":%.1f,\"lux\":%.0f,\"mq2\":%d,\"mq135\":%d,"
    "\"r2\":%d,\"r135\":%d,\"v2\":%.2f,\"v135\":%.2f,"
    "\"u2\":%.2f,\"u135\":%.2f,\"base2\":%d,\"base135\":%d,"
    "\"e2\":%d,\"e135\":%d,\"th2\":%d,\"th135\":%d,"
    "\"lv\":%u,\"score\":%d,\"trend\":%d,\"trend2\":%d,\"trend135\":%d,\"luxlow\":%d,"
    "\"learning\":%d,\"learn\":%d,\"warmup\":%d,\"warmpct\":%d,"
    "\"rssi\":%d,\"heap\":%u,\"up\":%lu,\"ip\":\"%s\",\"sta\":%d,"
    "\"apip\":\"%s\",\"wifiphase\":\"%s\",\"wifiop\":\"%s\",\"wifissid\":\"%s\","
    "\"wifiopssid\":\"%s\",\"netmsg\":\"%s\","
    "\"sht\":%d,\"shta\":%u,\"bh\":%d,\"oled\":%d,\"mq2ok\":%d,\"mq135ok\":%d,\"baseok\":%d,"
    "\"rst\":\"%s\",\"alarms\":%u,\"reason\":\"%s\"}",
    t, h, lx, curMq2, curMq135,
    rawMq2, rawMq135, v2, v135,
    u2, u135, baseMq2, baseMq135,
    effThMq2(), effThMq135(), thMq2, thMq135,
    (unsigned)curLevel, curScore, trend ? 1 : 0, trend2 ? 1 : 0, trend135 ? 1 : 0,
    luxLow ? 1 : 0, learning ? 1 : 0, pct, warmup ? 1 : 0, wpct,
    WiFi.RSSI(), (unsigned)ESP.getFreeHeap(), (unsigned long)(millis() / 1000), ipNow,
    staNow ? 1 : 0,
    apBuf, wifiPhaseStr(), wifiOpStr(), ssidE, opSsidE, msgE,
    shtOk ? 1 : 0, (unsigned)shtAddr, bhOk ? 1 : 0, oledOk ? 1 : 0,
    mq2Fault ? 0 : 1, mq135Fault ? 0 : 1, baseValid ? 1 : 0,
    resetReasonStr(), (unsigned)alarmCount, reason);
  noCache();
  server.send(200, "application/json", j);
}

static void handleCfgGet() {
  char j[340];
  snprintf(j, sizeof(j),
    "{\"th2\":%d,\"th135\":%d,\"tht\":%.1f,\"thh\":%.1f,\"thl\":%.1f,"
    "\"lo\":%.1f,\"lh\":%.1f,\"adapt\":%d,\"base2\":%d,\"base135\":%d,\"baseok\":%d}",
    thMq2, thMq135, thTempHigh, thHumHigh, thLuxLow,
    thTempLow, thHumLow, ((thMq2 <= 0 || thMq135 <= 0) ? 1 : 0),
    baseMq2, baseMq135, baseValid ? 1 : 0);
  noCache();
  server.send(200, "application/json", j);
}

// 只接受真正的数字。空字符串、纯空格、abc 之类一律判非法：
// 原来直接 toFloat()，空值会被解析成 0.0 —— 温度上限存成 0°C 时，室温 25°C 立刻 3 级高温报警。
static bool parseNumArg(const String &s, float &out, String &why) {
  if (s.length() == 0 || s.length() > 12) { why = "不能为空"; return false; }
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (!(isdigit((unsigned char)c) || c == '.' || c == '-' || c == '+')) {
      why = "含非法字符";
      return false;
    }
  }
  if (s == "-" || s == "." || s == "+") { why = "不是有效数字"; return false; }
  out = s.toFloat();
  return true;
}

static void handleCfgPost() {
  int   n2   = thMq2,     n135 = thMq135;
  float tH   = thTempHigh, hH = thHumHigh, lL = thLuxLow;
  const char *err = nullptr;
  float v = 0;
  String why;

  if (server.hasArg("th2")) {
    if (!parseNumArg(server.arg("th2"), v, why)) err = "MQ-2阈值不能为空或含非法字符";
    else n2 = (int)v;
  }
  if (!err && server.hasArg("th135")) {
    if (!parseNumArg(server.arg("th135"), v, why)) err = "MQ-135阈值不能为空或含非法字符";
    else n135 = (int)v;
  }
  if (!err && server.hasArg("tht")) {
    if (!parseNumArg(server.arg("tht"), v, why)) err = "温度上限不能为空或含非法字符";
    else tH = v;
  }
  if (!err && server.hasArg("thh")) {
    if (!parseNumArg(server.arg("thh"), v, why)) err = "湿度上限不能为空或含非法字符";
    else hH = v;
  }
  if (!err && server.hasArg("thl")) {
    if (!parseNumArg(server.arg("thl"), v, why)) err = "光照下限不能为空或含非法字符";
    else lL = v;
  }

  if (!err) {
    if (n2 != 0 && (n2 < 100 || n2 > 4000))            err = "MQ-2阈值需为0(自适应)或100~4000";
    else if (n135 != 0 && (n135 < 100 || n135 > 4000)) err = "MQ-135阈值需为0(自适应)或100~4000";
    else if (tH < 5.0f || tH > 80.0f)                  err = "温度上限需在5~80";
    else if (hH < 10.0f || hH > 100.0f)                err = "湿度上限需在10~100";
    else if (lL < 0.0f || lL > 10000.0f)               err = "光照下限需在0~10000";
  }

  if (err) {
    noCache();
    Serial.printf("[CFG] reject: %s\n", err);
    server.send(400, "application/json; charset=utf-8",
                String("{\"ok\":false,\"err\":\"") + err + "\"}");
    return;
  }

  thMq2 = n2; thMq135 = n135;
  thTempHigh = tH; thHumHigh = hH; thLuxLow = lL;
  // 高低限顺序自洽：上限被改到贴近下限时把下限推开，避免上下限交叉
  if (thTempHigh <= thTempLow + 2.0f) thTempLow = thTempHigh - 10.0f;
  if (thTempLow < -20.0f) thTempLow = -20.0f;
  if (thHumHigh <= thHumLow + 5.0f)   thHumLow  = thHumHigh - 20.0f;
  if (thHumLow < 0.0f) thHumLow = 0.0f;

  // 单路自适应：哪一路填 0，那一路就走基线；不再因为动了一路就把两路都关掉自适应
  adaptive = (thMq2 <= 0 || thMq135 <= 0);
  saveCfg();

  char j[180];
  snprintf(j, sizeof(j),
           "{\"ok\":true,\"th2\":%d,\"th135\":%d,\"tht\":%.1f,\"thh\":%.1f,\"thl\":%.1f}",
           thMq2, thMq135, thTempHigh, thHumHigh, thLuxLow);
  noCache();
  Serial.printf("[CFG] saved th2=%d th135=%d tht=%.1f thh=%.1f thl=%.1f\n",
                thMq2, thMq135, thTempHigh, thHumHigh, thLuxLow);
  server.send(200, "application/json", j);
}

static void handleHist() {
  String csv;
  csv.reserve(40 * HIST_N + 64);
  csv += "t,mq2,mq135,lux,t10,h10,lv\n";
  uint16_t start = (histHead + HIST_N - histCount) % HIST_N;
  for (uint16_t i = 0; i < histCount; i++) {
    Point &p = hist[(start + i) % HIST_N];
    char line[64];
    snprintf(line, sizeof(line), "%lu,%d,%d,%u,%d,%d,%u\n",
             (unsigned long)p.t, p.mq2, p.mq135, p.lux, p.t10, p.h10, p.lv);
    csv += line;
  }
  noCache();
  server.send(200, "text/csv; charset=utf-8", csv);
}

static void handleLog() {
  String csv = "time,level,reason,duration_s\n";
  uint16_t start = (logHead + 12 - logCount) % 12;
  for (uint8_t i = 0; i < logCount; i++) {
    LogEntry &e = logs[(start + i) % 12];
    // reason 已扩到 96 字节：单行缓冲必须 ≥ 时间戳+等级+reason+duration+换行，
    // 96 会在多异常同时报警时截掉持续时间和换行，CSV 行直接粘在一起
    char line[160];
    snprintf(line, sizeof(line), "%lu,%u,%s,%u\n",
             (unsigned long)e.t, e.lv, e.reason, e.dur);
    csv += line;
  }
  noCache();
  server.send(200, "text/csv; charset=utf-8", csv);
}

// ======================= WiFi 配网 API =======================
// 非阻塞扫描：第一次触发，之后轮询收结果（前端每 1.2s 拉一次）
static void handleWifiScan() {
  noCache();
  if (connBusy()) {          // 连接/换网在途时两边会抢同一份 scanComplete 结果
    server.send(200, "application/json; charset=utf-8",
                "{\"scanning\":1,\"msg\":\"正在连接/切换网络，请稍候\",\"list\":[]}");
    return;
  }
  String list;
  bool scanning = scanCollect(list);
  String body = "{\"scanning\":";
  body += scanning ? 1 : 0;
  body += ",\"list\":[";
  body += list;
  body += "]}";
  server.send(200, "application/json; charset=utf-8", body);
}

// 异步换网：候选凭据先进状态机验证，成功才写 NVS；前端轮询 /api/data 看 wifiop
static void handleWifiConnect() {
  String s = server.arg("ssid");
  String p = server.arg("pass");
  s.trim();                  // 名称两端的空格没有意义；密码不 trim（空格是合法字符）
  noCache();
  if (!s.length() || s.length() > 32) {
    server.send(400, "application/json; charset=utf-8",
                "{\"ok\":false,\"msg\":\"WiFi名称需为1~32字节\"}");
    return;
  }
  // WPA2 密码 8~63 位；留空表示开放网络。1~7 位提前拦下，省掉一次 15s 超时
  if (p.length() && (p.length() < 8 || p.length() > 63)) {
    server.send(400, "application/json; charset=utf-8",
                "{\"ok\":false,\"msg\":\"密码需为8~63位，开放网络请留空\"}");
    return;
  }
  if (connBusy()) {          // 连点会打断在途连接（disconnect + 重扫），必须互斥
    server.send(409, "application/json; charset=utf-8",
                "{\"ok\":false,\"msg\":\"正在切换网络，请稍候\"}");
    return;
  }
  connStart(s.c_str(), p.c_str(), 15000, true, true);
  Serial.printf("[WIFI] switch request: %s\n", s.c_str());
  server.send(200, "application/json; charset=utf-8",
              "{\"ok\":true,\"msg\":\"正在后台连接，结果见状态栏\"}");
}

// 忘记已保存的 WiFi：断开 STA、清 NVS，AP 保留（否则设备失联）
static void handleWifiForget() {
  staSsid[0] = 0;
  staPass[0] = 0;
  saveWifiCfg();
  connStep = ConnStep::IDLE;
  retryAtMs = 0;
  dropSinceMs = 0;
  netWasUp = false;
  WiFi.disconnect(false, false);
  WiFi.setAutoReconnect(false);
  wifiPhase = WifiPhase::OFFLINE;
  wifiOp = WifiOp::NONE;
  wifiOpSsid[0] = 0;
  snprintf(netMsg, sizeof(netMsg), "已清除保存的WiFi，仅 AP");
  applyIpBuf();
  noCache();
  Serial.println("[WIFI] saved credentials cleared");
  server.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}

static void setupWeb() {
  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html; charset=utf-8", PAGE_HTML); });
  server.on("/favicon.ico", HTTP_GET, []() { server.send(204); });
  server.on("/api/data", HTTP_GET, handleData);
  server.on("/api/config", HTTP_GET, handleCfgGet);
  server.on("/api/config", HTTP_POST, handleCfgPost);
  server.on("/api/hist", HTTP_GET, handleHist);
  server.on("/api/log", HTTP_GET, handleLog);
  server.on("/api/scan", HTTP_GET, handleWifiScan);
  server.on("/api/wifi", HTTP_POST, handleWifiConnect);
  server.on("/api/wifi/forget", HTTP_POST, handleWifiForget);
  server.on("/api/relearn", HTTP_POST, []() {
    noCache();
    if (warmup) {      // 预热期读数还在回落，此时重学会把基线学虚高
      server.send(409, "application/json; charset=utf-8",
                  "{\"ok\":false,\"msg\":\"预热中，等读数稳定后再重学\"}");
      return;
    }
    startLearning();
    server.send(200, "application/json", "{\"ok\":true}");
  });
  server.on("/api/silence", HTTP_POST, []() {
    silenceUntil = millis() + SILENCE_MS;
    noCache();
    server.send(200, "application/json", "{\"ok\":true}");
  });
  server.on("/api/health", HTTP_GET, []() {
    char j[200];
    snprintf(j, sizeof(j),
      "{\"sht\":%d,\"bh\":%d,\"oled\":%d,\"mq2ok\":%d,\"mq135ok\":%d,"
      "\"heap\":%u,\"up\":%lu,\"rst\":\"%s\"}",
      shtOk ? 1 : 0, bhOk ? 1 : 0, oledOk ? 1 : 0,
      mq2Fault ? 0 : 1, mq135Fault ? 0 : 1,
      (unsigned)ESP.getFreeHeap(), (unsigned long)(millis() / 1000), resetReasonStr());
    noCache();
    server.send(200, "application/json", j);
  });
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();
}

static void serialTask() {
  uint32_t now = millis();
  if (now - lastSerial < 1000) return;
  lastSerial = now;
  rtcRunSec = now / 1000;      // 记录本次运行时长，供下次复位判断冷/热机
  if (learning) {
    int pct = (int)((now - learnStart) * 100UL / LEARN_MS);
    if (pct > 100) pct = 100;
    Serial.printf("[LEARN] %d%%  MQ2=%d MQ135=%d  (保持环境正常)\n",
                  pct, rawMq2, rawMq135);
    return;
  }
  Serial.printf("[DATA] T=%.1fC H=%.0f%% LUX=%.0f  MQ2=%d MQ135=%d  BASE=%d/%d TH=%d/%d  LV=%u SCORE=%d%s%s%s\n",
                isnan(curT) ? 0 : curT, isnan(curH) ? 0 : curH, isnan(curLux) ? 0 : curLux,
                curMq2, curMq135, baseMq2, baseMq135, effThMq2(), effThMq135(),
                curLevel, curScore, warmup ? " WARMUP" : "", trend ? " TREND" : "", luxLow ? " LUXLOW" : "");
}

static void btnTask() {
#if USE_BTN
  static bool prev = false;
  bool pressed = (digitalRead(PIN_BTN) == LOW);
  if (pressed && !prev) {
    Serial.printf("[MARK] t=%lu ms  BOOT pressed (gas start)\n", (unsigned long)millis());
  }
  prev = pressed;
#endif
}

// ======================= setup / loop =======================
void setup() {
  Serial.begin(115200);
  delay(300);
  bootMs = millis();
  Serial.printf("\n%s %s\n", AP_SSID, FW_VER);

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
#if USE_ONBOARD_LED
  pinMode(PIN_LED_ONBOARD, OUTPUT);
#endif
#if USE_BTN
  pinMode(PIN_BTN, INPUT_PULLUP);
#endif
  digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_LED, LOW);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  i2cRecover();
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(20);
  i2cScan();

  oledOk = i2cPresent(OLED_ADDR);

  shtOk = sht.begin(SHT_ADDR_A);
  if (shtOk) shtAddr = SHT_ADDR_A;
  else {
    shtOk = sht.begin(SHT_ADDR_B);
    shtAddr = shtOk ? SHT_ADDR_B : 0;
  }
  bhOk = lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, BH_ADDR, &Wire);

#if USE_OLED
  if (oledOk) {
    u8g2.begin();
    // U8g2 的 SSD1306 初始化默认发 0xA1（段重映射），本板会左右镜像；
    // LovyanGFX 默认 0xA0 所以发 0xA1。U8g2 下要发 0xA0 纠正。
    u8g2.sendF("c", 0xA0);
  }
#endif
#if USE_DHT
  dht.begin();
#endif
  Serial.printf("[SENSOR] SHT30 %s, BH1750 %s, OLED %s\n",
                shtOk ? "OK" : "NOT FOUND", bhOk ? "OK" : "NOT FOUND", oledOk ? "OK" : "NOT FOUND");

  loadCfg();
  startNet();
  configTime(8 * 3600, 0, "ntp.aliyun.com", "cn.pool.ntp.org");
  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.printf("[MDNS] http://%s.local\n", MDNS_NAME);
  }
  setupWeb();

  // 有 NVS 基线就沿用，不再每次开机都无条件重学 30s。
  // 原来的行为：断电重启/看门狗复位后立即 startLearning()，若环境异常或 MQ 刚上电还在
  // 预热漂移，会把基线学歪（实测出现过 TH 被顶到 2823，打火机只能到 2 级）。
  // v1.5：冷启动先进预热期，无基线也等读数走平后再学；已有基线若明显虚高会自动重学一次。
  // 冷启动判定不能只看 esp_reset_reason：烧录后的自动复位是 ESP_RST_SW，
// 冷板刚烧完会因此跳过预热。改用 RTC 运行标记 + 上次运行时长：
// 拔电/首次上电 RTC 被清空 → 冷启动；软复位/看门狗且已运行 ≥30s → 热机，跳过。
  uint32_t prevRunSec = rtcRunSec;
  bool magicSeen = (rtcRunMagic == RTC_RUN_MAGIC);
  bool hotRun = (magicSeen && prevRunSec >= RTC_WARM_MIN_SEC);
  rtcRunMagic = RTC_RUN_MAGIC;
  rtcRunSec = 0;
  if (!hotRun) {
    warmupBegin();
    if (!magicSeen) Serial.println("[WARMUP] cold boot (no RTC run marker)");
    else Serial.printf("[WARMUP] cold boot (last run only %lus)\n", (unsigned long)prevRunSec);
  } else {
    Serial.printf("[WARMUP] hot reset (last run %lus), skip warmup\n",
                  (unsigned long)prevRunSec);
  }

  if (baseValid) {
    Serial.printf("[BASE] restored from NVS base=%d/%d th=%d/%d (skip relearn)\n",
                  baseMq2, baseMq135, effThMq2(), effThMq135());
    learnRetry = 3;      // 已有可用基线：关闭自动重试，需要重学请用网页按钮
  } else if (warmup) {
    pendingLearn = true;
    Serial.println("[BASE] no baseline, defer learning until warmup ends");
  } else {
    startLearning();
  }

  Serial.printf("[READY] AP http://%s  STA http://%s\n",
                WiFi.softAPIP().toString().c_str(), WiFi.localIP().toString().c_str());
}

void loop() {
  server.handleClient();
  btnTask();
  connTick();          // WiFi 状态机：异步扫描/连接/自愈，非阻塞
  netTask();
  learnTask();
  baseRetryTask();
  sampleTask();
  sensorRecoverTask();
  outputTask();
  oledTask();
  histTask();
  serialTask();
}