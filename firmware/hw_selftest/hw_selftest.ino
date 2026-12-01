/*
 * 整机硬件自检固件（天问 ESP32C3-Pro）
 * ------------------------------------------------------------
 * 覆盖：I2C 总线/互短/解锁、OLED、SHT30、BH1750、MQ-2、MQ-135、
 *       DHT11（可选）、LED、蜂鸣器、板载 LED、复位原因、Flash/MAC
 *
 * 接线假设（与 docs/接线方案.md 一致）：
 *   I2C SDA=5 SCL=6；OLED 0x3C；BH1750 0x23；SHT30 0x44/0x45
 *   MQ-2 AOUT=GPIO0；MQ-135 AOUT=GPIO1（3.3V 供电，无分压）
 *   蜂鸣器=GPIO3；LED=GPIO4；DHT11=GPIO10；板载 LED=GPIO7
 *
 * 说明：本固件只做检查，不联网。串口 115200。
 */

#include <Wire.h>
#include <U8g2lib.h>
#include <DHT.h>
#include <esp_system.h>
#include <math.h>

// ======================= 引脚 =======================
#define PIN_SDA          5
#define PIN_SCL          6
#define PIN_MQ2          0
#define PIN_MQ135        1
#define PIN_BUZZER       3
#define PIN_LED          4
#define PIN_LED_ONBOARD  7
#define PIN_DHT          10

#define OLED_ADDR        0x3C
#define BH_ADDR          0x23
#define SHT_ADDR_A       0x44
#define SHT_ADDR_B       0x45
#define DIV_RATIO        1.0f   // 3.3V 直连

#define MQ_SAMPLES       32

// 硬件 I2C：与 SHT30/BH1750 共用 Wire，避免软件 I2C 抢占 5/6 脚
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, PIN_SCL, PIN_SDA);
DHT dht(PIN_DHT, DHT11);

uint8_t shtAdr = 0;
bool oledOk = false, shtOk = false, bhOk = false;
bool mq2Ok = false, mq135Ok = false, dhtOk = false;
float shtT = NAN, shtH = NAN, lux = NAN, dhtT = NAN, dhtH = NAN;
int mq2Raw = 0, mq135Raw = 0;
float mq2V = 0, mq135V = 0;
int mq2Min = 0, mq2Max = 0, mq135Min = 0, mq135Max = 0;
uint32_t lastCycle = 0, lastOled = 0, lastBeat = 0;
uint8_t dhtFailCount = 0;

// MQ 统计结构（必须放在函数之前，Arduino 预处理器会先生成函数原型）
struct AdcStat { int mn, mx, avg; float v; bool rail, stuck; };

// ======================= I2C 基础 =======================
static uint8_t crc8(const uint8_t *d, int n) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
  }
  return crc;
}

static bool probe(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

static uint8_t wr2(uint8_t a, uint8_t c1, uint8_t c2) {
  Wire.beginTransmission(a);
  Wire.write(c1); Wire.write(c2);
  return Wire.endTransmission();
}

static uint8_t wr1(uint8_t a, uint8_t v) {
  Wire.beginTransmission(a);
  Wire.write(v);
  return Wire.endTransmission();
}

// 空闲电平与互短检测（必须在 Wire.begin 之前做）
static void lineDiag() {
  pinMode(PIN_SDA, INPUT_PULLUP);
  pinMode(PIN_SCL, INPUT_PULLUP);
  delay(3);
  int idleSda = digitalRead(PIN_SDA), idleScl = digitalRead(PIN_SCL);

  pinMode(PIN_SDA, OUTPUT); digitalWrite(PIN_SDA, LOW); delay(3);
  int sclWhenSdaLow = digitalRead(PIN_SCL);
  pinMode(PIN_SDA, INPUT_PULLUP); delay(3);

  pinMode(PIN_SCL, OUTPUT); digitalWrite(PIN_SCL, LOW); delay(3);
  int sdaWhenSclLow = digitalRead(PIN_SDA);
  pinMode(PIN_SCL, INPUT_PULLUP); delay(3);

  Serial.printf("[LINE] idle SDA=%d SCL=%d (期望 1/1)\n", idleSda, idleScl);
  Serial.printf("[LINE] SDA_LOW->SCL=%d, SCL_LOW->SDA=%d (期望 1/1，否则两线互短)\n",
                sclWhenSdaLow, sdaWhenSclLow);
}

// 9 个 SCL 脉冲 + STOP，解锁被从机拉死的总线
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
  Serial.printf("[LINE] bus recovery done, idle SDA=%d SCL=%d\n",
                digitalRead(PIN_SDA), digitalRead(PIN_SCL));
}

static void scanBus() {
  int n = 0;
  Serial.println("[I2C] scan:");
  for (uint8_t a = 1; a < 127; a++) {
    if (probe(a)) {
      const char *tag = a == OLED_ADDR ? "OLED" :
                        a == BH_ADDR ? "BH1750" :
                        a == SHT_ADDR_A ? "SHT30(A)" :
                        a == SHT_ADDR_B ? "SHT30(B)" : "?";
      Serial.printf("  0x%02X  %s\n", a, tag);
      n++;
    }
  }
  Serial.printf("[I2C] found %d device(s)\n", n);
}

// ======================= SHT30 (SHT3x 命令集) =======================
static bool shtReadWords(uint8_t c1, uint8_t c2, uint8_t waitMs,
                         uint16_t *w1, uint16_t *w2, bool *crcOk) {
  if (wr2(shtAdr, c1, c2) != 0) return false;
  delay(waitMs);
  if (Wire.requestFrom((uint8_t)shtAdr, (uint8_t)6) != 6) return false;
  uint8_t b[6];
  for (int i = 0; i < 6; i++) b[i] = Wire.read();
  *crcOk = (crc8(b, 2) == b[2]) && (crc8(b + 3, 2) == b[5]);
  *w1 = ((uint16_t)b[0] << 8) | b[1];
  *w2 = ((uint16_t)b[3] << 8) | b[4];
  return true;
}

static bool shtMeasure() {
  uint16_t st = 0, sr = 0;
  bool ck = false;
  if (!shtReadWords(0x24, 0x00, 20, &st, &sr, &ck)) return false;
  if (!ck) return false;
  shtT = -45.0f + 175.0f * st / 65535.0f;
  shtH = 100.0f * sr / 65535.0f;
  return true;
}

static bool shtStart() {
  if (!shtAdr) return false;
  uint8_t e = wr2(shtAdr, 0x30, 0xA2);   // 软复位
  Serial.printf("[SHT30] reset @0x%02X wr=%d\n", shtAdr, e);
  delay(15);
  uint16_t w1 = 0, w2 = 0;
  bool ck = false;
  if (shtReadWords(0x37, 0x80, 5, &w1, &w2, &ck)) {
    Serial.printf("[SHT30] addr=0x%02X SN=0x%04X%04X crc=%s\n",
                  shtAdr, w1, w2, ck ? "ok" : "BAD");
  } else {
    Serial.printf("[SHT30] serial read FAIL @0x%02X\n", shtAdr);
    return false;
  }
  bool m = shtMeasure();
  Serial.printf("[SHT30] measure %s T=%.2f RH=%.2f\n", m ? "OK" : "FAIL", shtT, shtH);
  return ck && m;
}

// ======================= BH1750 =======================
static bool bhStart() {
  uint8_t e1 = wr1(BH_ADDR, 0x01);   // power on
  delay(10);
  uint8_t e2 = wr1(BH_ADDR, 0x10);   // continuous high-res
  Serial.printf("[BH1750] start wr=%d/%d\n", e1, e2);
  return e1 == 0 && e2 == 0;
}

static bool bhRead() {
  int n = Wire.requestFrom((uint8_t)BH_ADDR, (uint8_t)2);
  if (n != 2) {
    static uint8_t dbg = 0;
    if (dbg < 5) { dbg++; Serial.printf("[BH1750] read n=%d\n", n); }
    return false;
  }
  uint16_t raw = ((uint16_t)Wire.read() << 8) | Wire.read();
  lux = raw / 1.2f;
  return true;
}

// ======================= MQ 统计 =======================
static AdcStat readAdcStat(uint8_t pin) {
  AdcStat s;
  s.mn = 4095; s.mx = 0;
  long sum = 0;
  for (int i = 0; i < MQ_SAMPLES; i++) {
    int v = analogRead(pin);
    if (v < s.mn) s.mn = v;
    if (v > s.mx) s.mx = v;
    sum += v;
    delayMicroseconds(200);
  }
  s.avg = (int)(sum / MQ_SAMPLES);
  s.v = s.avg * 3.3f / 4095.0f * DIV_RATIO;
  s.rail = (s.avg <= 5 || s.avg >= 4090);
  s.stuck = ((s.mx - s.mn) <= 2);
  return s;
}

// ======================= 输出自检 =======================
static void outputTest() {
  Serial.println("[OUT] LED 闪烁 3 次 + 蜂鸣器 3 声...");
  for (int i = 0; i < 3; i++) {
    digitalWrite(PIN_LED, HIGH);
    digitalWrite(PIN_BUZZER, HIGH);
    delay(90);
    digitalWrite(PIN_LED, LOW);
    digitalWrite(PIN_BUZZER, LOW);
    delay(180);
  }
}

// ======================= OLED 绘制 =======================
static void drawOled() {
  if (!oledOk) return;
  char l1[28], l2[28], l3[28], l4[28];
  snprintf(l1, sizeof(l1), "3C:%d 23:%d 44/45:%d",
           probe(0x3C) ? 1 : 0, probe(0x23) ? 1 : 0,
           (probe(0x44) || probe(0x45)) ? 1 : 0);
  snprintf(l2, sizeof(l2), "MQ2 %d %.1fV %s", mq2Raw, mq2V,
           mq2Ok ? "OK" : "BAD");
  snprintf(l3, sizeof(l3), "MQ135 %d %.1fV %s", mq135Raw, mq135V,
           mq135Ok ? "OK" : "BAD");
  if (shtOk && bhOk)   snprintf(l4, sizeof(l4), "%.1fC %.0f%% %.0flux", shtT, shtH, lux);
  else if (shtOk)      snprintf(l4, sizeof(l4), "%.1fC %.0f%% BH FAIL", shtT, shtH);
  else if (bhOk)       snprintf(l4, sizeof(l4), "SHT FAIL %.0flux", lux);
  else                 snprintf(l4, sizeof(l4), "SHT/BH FAIL");

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);
  u8g2.drawStr(0, 9, "HW SELFTEST  TWEN51 C3");
  u8g2.drawStr(0, 21, l1);
  u8g2.drawStr(0, 33, l2);
  u8g2.drawStr(0, 45, l3);
  u8g2.drawStr(0, 57, l4);
  int okCount = (oledOk ? 1 : 0) + (shtOk ? 1 : 0) + (bhOk ? 1 : 0)
              + (mq2Ok ? 1 : 0) + (mq135Ok ? 1 : 0) + (dhtOk ? 1 : 0);
  u8g2.setFont(u8g2_font_7x14B_tf);
  char s[8];
  snprintf(s, sizeof(s), "%d/6", okCount);
  u8g2.drawStr(92, 22, s);
  u8g2.sendBuffer();
}

// ======================= 周期检查 =======================
static void cycleCheck() {
  // SHT30
  shtOk = shtMeasure();
  if (!shtOk && shtAdr) {
    static uint8_t e = 0;
    if (++e >= 3) { e = 0; Serial.println("[SHT30] repeated fail, re-init"); shtStart(); }
  }

  // BH1750
  bhOk = bhRead();
  if (!bhOk) {
    static uint8_t e = 0;
    if (++e >= 3) { e = 0; Serial.println("[BH1750] repeated fail, re-init"); bhStart(); }
  }

  // MQ
  AdcStat s2 = readAdcStat(PIN_MQ2);
  AdcStat s135 = readAdcStat(PIN_MQ135);
  mq2Raw = s2.avg; mq2V = s2.v; mq2Min = s2.mn; mq2Max = s2.mx;
  mq135Raw = s135.avg; mq135V = s135.v; mq135Min = s135.mn; mq135Max = s135.mx;
  mq2Ok = !s2.rail && !s2.stuck;
  mq135Ok = !s135.rail && !s135.stuck;

  // DHT11
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (!isnan(t) && !isnan(h)) {
    dhtT = t; dhtH = h; dhtOk = true; dhtFailCount = 0;
  } else {
    dhtOk = false;
    if (dhtFailCount < 255) dhtFailCount++;
  }

  // 串口汇总
  Serial.printf("[CHK] MQ2V=%.2fV | SHT30 %s T=%.2fC RH=%.2f%% | BH1750 %s %.1flux | "
                "MQ2 %d(%d..%d,%.2fV,%s) MQ135 %d(%d..%d,%.2fV,%s) | DHT11 %s %.1fC %.0f%% | OLED %s\n",
                s2.v,
                shtOk ? "OK" : "FAIL", isnan(shtT) ? 0 : shtT, isnan(shtH) ? 0 : shtH,
                bhOk ? "OK" : "FAIL", isnan(lux) ? 0 : lux,
                s2.avg, s2.mn, s2.mx, s2.v, s2.rail ? "RAIL" : (s2.stuck ? "STUCK" : "OK"),
                s135.avg, s135.mn, s135.mx, s135.v, s135.rail ? "RAIL" : (s135.stuck ? "STUCK" : "OK"),
                dhtOk ? "OK" : "FAIL", isnan(dhtT) ? 0 : dhtT, isnan(dhtH) ? 0 : dhtH,
                oledOk ? "OK" : "FAIL");

  // 全丢设备 -> 总线解锁
  static uint8_t allBad = 0;
  if (!shtOk && !bhOk && !oledOk) {
    if (++allBad >= 3) {
      allBad = 0;
      Serial.println("[WARN] all I2C devices missing -> bus recovery");
      i2cRecover();
      Wire.begin(PIN_SDA, PIN_SCL);
      Wire.setClock(100000);
      Wire.setTimeOut(20);
      shtAdr = probe(SHT_ADDR_A) ? SHT_ADDR_A : (probe(SHT_ADDR_B) ? SHT_ADDR_B : 0);
      shtStart();
      bhOk = bhStart();
      scanBus();
    }
  } else {
    allBad = 0;
  }
}

// ======================= setup =======================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n===== HW SELFTEST v1 =====");
  Serial.printf("Chip: %s rev%d  Flash:%luKB  MAC:%012llX\n",
                ESP.getChipModel(), ESP.getChipRevision(),
                (unsigned long)(ESP.getFlashChipSize() / 1024),
                (unsigned long long)ESP.getEfuseMac());
  Serial.printf("Reset reason: %d\n", (int)esp_reset_reason());
  Serial.printf("Pins: SDA=%d SCL=%d MQ2=%d MQ135=%d BUZ=%d LED=%d DHT=%d\n",
                PIN_SDA, PIN_SCL, PIN_MQ2, PIN_MQ135, PIN_BUZZER, PIN_LED, PIN_DHT);
  Serial.println("MQ 供电: 3.3V 直连（无分压），DIV_RATIO=1.0\n");

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_LED_ONBOARD, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  digitalWrite(PIN_LED, LOW);
  digitalWrite(PIN_LED_ONBOARD, LOW);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  lineDiag();
  i2cRecover();
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
  scanBus();

  oledOk = probe(OLED_ADDR);
  shtAdr = probe(SHT_ADDR_A) ? SHT_ADDR_A : (probe(SHT_ADDR_B) ? SHT_ADDR_B : 0);
  Serial.printf("[I2C] OLED=%d SHT_ADDR=0x%02X BH=%d\n",
                oledOk ? 1 : 0, shtAdr, probe(BH_ADDR) ? 1 : 0);

  // 传感器先初始化，OLED 后初始化（两者共用 Wire）
  shtOk = shtStart();
  bhOk = bhStart();
  delay(180);

  if (oledOk) {
    u8g2.begin();
    // U8g2 的 SSD1306 初始化默认已发 0xA1（段重映射），这块板子会左右镜像；
    // LovyanGFX 默认 0xA0，所以它发 0xA1。U8g2 下要发 0xA0 才是纠正。
    u8g2.sendF("c", 0xA0);
    Serial.println("[OLED] init OK (HW I2C), 0xA0 sent (un-mirror)");
  } else {
    Serial.println("[OLED] 0x3C NOT FOUND");
  }

  dht.begin();

  outputTest();

  Serial.println("[READY] 进入 2s 周期检查；串口 115200\n");
  lastCycle = millis() - 2000;   // 立即执行一次
}

void loop() {
  uint32_t now = millis();

  if (now - lastCycle >= 2000) {
    lastCycle = now;
    cycleCheck();
  }
  if (now - lastOled >= 500) {
    lastOled = now;
    drawOled();
  }
  if (now - lastBeat >= 2000) {
    lastBeat = now;
    digitalWrite(PIN_LED_ONBOARD, !digitalRead(PIN_LED_ONBOARD));
  }
}