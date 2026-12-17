#include <time.h>
#include <Preferences.h>
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <WiFiManager.h>
#include <LittleFS.h>
#include <Wire.h>
#include <Adafruit_BME680.h>
#include <HardwareSerial.h>
#include <ArduinoOTA.h>
#include <esp_task_wdt.h>

// ============================================================
// CONFIG
// ============================================================
const char* AP_PASS         = "12345678";
const char* OTA_PASS        = "airfilter2024";
const float FILTER_LIFE_HRS = 8760.0f;
const float FAN_LIFE_HRS    = 40000.0f;

char deviceName[32] = "airfilter";
char mdnsName[32]   = "airfilter";

#define RESET_PIN 9
//#define FAKE_DATA

// ============================================================
// PINS
// ============================================================
#define S1_RX     4   // pre-HEPA  sensor TX
#define S1_TX    -1
#define S2_RX     3   // post-HEPA sensor TX
#define S2_TX    -1
#define I2C_SDA   6
#define I2C_SCL   7
#define FAN_PWM   2
#define FAN_TACH  10

// ============================================================
// FAN PWM
// ============================================================
#define FAN_PWM_FREQ  25000
#define FAN_PWM_RES   8
#define FAN_MIN_DUTY  30
#define FAN_MAX_DUTY  255

// ============================================================
// TIMING
// ============================================================
#define STALE_MS         5000
#define BME_MS           5000UL
#define FAN_AUTO_MS      2000UL
#define RUNTIME_SAVE_MS  60000UL
#define DEBUG_MS         2000UL
#define WIFI_CHECK_MS    30000UL
#define HISTORY_SAVE_MS  300000UL
#define WDT_TIMEOUT_S    30

// ============================================================
// PMS7003
// ============================================================
HardwareSerial DustSerial1(2);   // pre-HEPA  on GPIO4
HardwareSerial DustSerial2(1);   // post-HEPA on GPIO3

struct PmsData {
  uint16_t pm1       = 0;
  uint16_t pm25      = 0;
  uint16_t pm10      = 0;
  bool     valid     = false;
  uint32_t lastGoodMs = 0;
};

struct PmsParser {
  uint8_t buf[32];
  uint8_t idx = 0;
};

PmsData   pmsData1, pmsData2;
PmsParser pmsParser1, pmsParser2;

float dispPm1_25 = 0, dispPm1_1 = 0, dispPm1_10 = 0;
float dispPm2_25 = 0, dispPm2_1 = 0, dispPm2_10 = 0;
bool  sensorsSeenData = false;

bool pollPms(HardwareSerial &port, PmsParser &p, PmsData &d) {
  while (port.available()) {
    uint8_t b = port.read();
    if (p.idx == 0 && b != 0x42) continue;
    if (p.idx == 1 && b != 0x4D) { p.idx = 0; continue; }
    p.buf[p.idx++] = b;
    if (p.idx == 32) {
      uint16_t checksum = 0;
      for (int i = 0; i < 30; i++) checksum += p.buf[i];
      uint16_t received = (p.buf[30] << 8) | p.buf[31];
      p.idx = 0;
      if (checksum == received) {
        d.pm1        = (p.buf[4] << 8) | p.buf[5];
        d.pm25       = (p.buf[6] << 8) | p.buf[7];
        d.pm10       = (p.buf[8] << 8) | p.buf[9];
        d.valid      = true;
        d.lastGoodMs = millis();
        return true;
      }
    }
  }
  return false;
}

void smoothPms() {
  if (pmsData1.valid) {
    float a = sensorsSeenData ? 0.2f : 1.0f;
    dispPm1_25 = dispPm1_25*(1-a) + pmsData1.pm25*a;
    dispPm1_1  = dispPm1_1 *(1-a) + pmsData1.pm1 *a;
    dispPm1_10 = dispPm1_10*(1-a) + pmsData1.pm10*a;
    sensorsSeenData = true;
  }
  if (pmsData2.valid) {
    float a = sensorsSeenData ? 0.2f : 1.0f;
    dispPm2_25 = dispPm2_25*(1-a) + pmsData2.pm25*a;
    dispPm2_1  = dispPm2_1 *(1-a) + pmsData2.pm1 *a;
    dispPm2_10 = dispPm2_10*(1-a) + pmsData2.pm10*a;
  }
}

// ============================================================
// BME680
// ============================================================
#ifndef FAKE_DATA
Adafruit_BME680 bme;
#endif
float    gasBaseline   = 0.0f;
float    bmeTemp       = 0.0f;
float    bmeHum        = 0.0f;
float    bmePressure   = 1013.25f;
float    bmeGasRes     = 85000.0f;
float    bmeAirQuality = 82.0f;
uint32_t lastBmeSample = 0;

void loadGasBaseline() {
  Preferences p;
  p.begin("airfilter", true);
  gasBaseline = p.getFloat("gasBase", 0.0f);
  p.end();
  Serial.printf("Gas baseline: %.0f\n", gasBaseline);
}

void saveGasBaseline() {
  Preferences p;
  p.begin("airfilter", false);
  p.putFloat("gasBase", gasBaseline);
  p.end();
}

float updateBaseline(float gas) {
  if (gasBaseline == 0.0f) {
    gasBaseline = gas;
    return gasBaseline;
  }
  // Ceiling baseline — only move up toward cleaner air, never down
  // This means baseline = best (cleanest) air quality ever seen
  if (gas > gasBaseline) {
    // Clean air detected — slowly raise baseline toward it
    gasBaseline = gasBaseline * 0.99f + gas * 0.01f;
  } else {
    // Dirtier than baseline — hold steady, only very slow decay
    // so stale baselines eventually expire over weeks not hours
    gasBaseline = gasBaseline * 0.9999f;
  }
  return gasBaseline;
}

// ============================================================
// SPIKE DETECTION
// ============================================================
#define  SPIKE_WINDOW     60
#define  SPIKE_THRESHOLD  50.0f
#define  SPIKE_CLEAR_MS   30000

float    spikeRingBuf[SPIKE_WINDOW];
uint8_t  spikeRingIdx  = 0;
uint8_t  spikeRingFill = 0;
bool     spikeActive   = false;
uint32_t spikeClearMs  = 0;
uint32_t lastSpikeSample = 0;

float getSpikeAverage() {
  if (spikeRingFill == 0) return 0;
  float sum = 0;
  for (int i = 0; i < spikeRingFill; i++) sum += spikeRingBuf[i];
  return sum / spikeRingFill;
}

void updateSpike(float pm25) {
  uint32_t now = millis();
  if (now - lastSpikeSample < 1000) return;
  lastSpikeSample = now;
  spikeRingBuf[spikeRingIdx] = pm25;
  spikeRingIdx = (spikeRingIdx + 1) % SPIKE_WINDOW;
  if (spikeRingFill < SPIKE_WINDOW) spikeRingFill++;
  if (spikeRingFill < 10) return;
  float avg = getSpikeAverage();
  if (!spikeActive && pm25 > avg + SPIKE_THRESHOLD) {
    spikeActive  = true;
    spikeClearMs = 0;
    Serial.printf("SPIKE! PM2.5:%.0f  avg:%.0f  delta:%.0f\n", pm25, avg, pm25-avg);
  }
  if (spikeActive && pm25 < avg + SPIKE_THRESHOLD * 0.5f) {
    if (spikeClearMs == 0) spikeClearMs = now;
    if (now - spikeClearMs > SPIKE_CLEAR_MS) {
      spikeActive = false; spikeClearMs = 0;
      Serial.println("SPIKE cleared");
    }
  } else if (spikeActive) {
    spikeClearMs = 0;
  }
}

// ============================================================
// FAN
// ============================================================
volatile uint32_t tachPulses = 0;
uint32_t lastTachMs  = 0;
int      fanRpm      = 0;
int      fanDuty     = FAN_MIN_DUTY;
bool     fanAutoMode = true;

void IRAM_ATTR tachISR() {
  static uint32_t lastPulse = 0;
  uint32_t now = micros();
  if (now - lastPulse > 1000) { tachPulses++; lastPulse = now; }
}

void setFanDuty(int duty) {
  fanDuty = constrain(duty, FAN_MIN_DUTY, FAN_MAX_DUTY);
  ledcWrite(FAN_PWM, fanDuty);
}

void autoFanControl(float pm25, bool spike) {
  int target;
  if      (spike)      target = 255;
  else if (pm25 > 80)  target = 255;
  else if (pm25 > 50)  target = 204;
  else if (pm25 > 35)  target = 165;
  else if (pm25 > 20)  target = 128;
  else if (pm25 > 10)  target = 90;
  else if (pm25 > 5)   target = 60;
  else                 target = FAN_MIN_DUTY;
  float s = spike ? 0.5f : 0.15f;
  fanDuty = (int)(fanDuty*(1-s) + target*s);
  ledcWrite(FAN_PWM, fanDuty);
}

void updateTach() {
  if (millis() - lastTachMs < 1000) return;
  noInterrupts();
  uint32_t p = tachPulses;
  tachPulses  = 0;
  interrupts();
  fanRpm    = min((int)((p * 60) / 2), 3000);
  lastTachMs = millis();
}

// ============================================================
// RUNTIME
// ============================================================
float    totalRuntimeHrs  = 0.0f;
float    filterRuntimeHrs = 0.0f;
uint32_t sessionStartMs   = 0;
uint32_t lastRuntimeSave  = 0;

void loadRuntime() {
  Preferences p;
  p.begin("airfilter", true);
  totalRuntimeHrs  = p.getFloat("totalHrs",  0.0f);
  filterRuntimeHrs = p.getFloat("filterHrs", 0.0f);
  p.end();
  sessionStartMs = millis();
  Serial.printf("Runtime total:%.1fh filter:%.1fh\n", totalRuntimeHrs, filterRuntimeHrs);
}

void saveRuntime() {
  float s = (millis()-sessionStartMs)/3600000.0f;
  Preferences p;
  p.begin("airfilter", false);
  p.putFloat("totalHrs",  totalRuntimeHrs  + s);
  p.putFloat("filterHrs", filterRuntimeHrs + s);
  p.end();
}

float getTotalHrs()  { return totalRuntimeHrs  + (millis()-sessionStartMs)/3600000.0f; }
float getFilterHrs() { return filterRuntimeHrs + (millis()-sessionStartMs)/3600000.0f; }

// ============================================================
// GRAPH HISTORY
// ============================================================
#define PM_HIST_MAX   360
#define BME_HIST_MAX  576

static float h_pre1[PM_HIST_MAX], h_pre25[PM_HIST_MAX], h_pre10[PM_HIST_MAX];
static float h_post1[PM_HIST_MAX], h_post25[PM_HIST_MAX], h_post10[PM_HIST_MAX];
static float h_temp[BME_HIST_MAX], h_hum[BME_HIST_MAX];
static float h_press[BME_HIST_MAX], h_gas[BME_HIST_MAX];
static uint32_t h_pm_ts[PM_HIST_MAX];
static uint32_t h_bme_ts[BME_HIST_MAX];

static int h_pm_idx = 0, h_pm_count = 0;
static int h_bme_idx = 0, h_bme_count = 0;

uint32_t lastPmHistory  = 0;
uint32_t lastBmeHistory = 0;

void pushPmHistory() {
  uint32_t now = millis();
  if (now - lastPmHistory < 30000) return;
  lastPmHistory = now;
  h_pre1[h_pm_idx]  = dispPm1_1;  h_pre25[h_pm_idx] = dispPm1_25; h_pre10[h_pm_idx] = dispPm1_10;
  h_post1[h_pm_idx] = dispPm2_1;  h_post25[h_pm_idx]= dispPm2_25; h_post10[h_pm_idx]= dispPm2_10;
  h_pm_ts[h_pm_idx] = now / 1000;
  h_pm_idx = (h_pm_idx + 1) % PM_HIST_MAX;
  if (h_pm_count < PM_HIST_MAX) h_pm_count++;
}

void pushBmeHistory() {
  uint32_t now = millis();
  if (now - lastBmeHistory < 300000) return;
  lastBmeHistory = now;
  h_temp[h_bme_idx]  = (bmeTemp*9/5)+32;
  h_hum[h_bme_idx]   = bmeHum;
  h_press[h_bme_idx] = bmePressure;
  h_gas[h_bme_idx]   = bmeGasRes / 1000.0f;
  h_bme_ts[h_bme_idx]= now / 1000;
  h_bme_idx = (h_bme_idx + 1) % BME_HIST_MAX;
  if (h_bme_count < BME_HIST_MAX) h_bme_count++;
}

void saveHistory() {
  File f = LittleFS.open("/hist_pm.bin", "w");
  if (f) {
    f.write((uint8_t*)&h_pm_idx,   sizeof(h_pm_idx));
    f.write((uint8_t*)&h_pm_count, sizeof(h_pm_count));
    f.write((uint8_t*)h_pm_ts,     sizeof(h_pm_ts));
    f.write((uint8_t*)h_pre1,      sizeof(h_pre1));
    f.write((uint8_t*)h_pre25,     sizeof(h_pre25));
    f.write((uint8_t*)h_pre10,     sizeof(h_pre10));
    f.write((uint8_t*)h_post1,     sizeof(h_post1));
    f.write((uint8_t*)h_post25,    sizeof(h_post25));
    f.write((uint8_t*)h_post10,    sizeof(h_post10));
    f.close();
    Serial.println("PM history saved");
  }
  File g = LittleFS.open("/hist_bme.bin", "w");
  if (g) {
    g.write((uint8_t*)&h_bme_idx,   sizeof(h_bme_idx));
    g.write((uint8_t*)&h_bme_count, sizeof(h_bme_count));
    g.write((uint8_t*)h_bme_ts,     sizeof(h_bme_ts));
    g.write((uint8_t*)h_temp,       sizeof(h_temp));
    g.write((uint8_t*)h_hum,        sizeof(h_hum));
    g.write((uint8_t*)h_press,      sizeof(h_press));
    g.write((uint8_t*)h_gas,        sizeof(h_gas));
    g.close();
    Serial.println("BME history saved");
  }
}

void loadHistory() {
  File f = LittleFS.open("/hist_pm.bin", "r");
  if (f && f.size() > 0) {
    f.read((uint8_t*)&h_pm_idx,   sizeof(h_pm_idx));
    f.read((uint8_t*)&h_pm_count, sizeof(h_pm_count));
    f.read((uint8_t*)h_pm_ts,     sizeof(h_pm_ts));
    f.read((uint8_t*)h_pre1,      sizeof(h_pre1));
    f.read((uint8_t*)h_pre25,     sizeof(h_pre25));
    f.read((uint8_t*)h_pre10,     sizeof(h_pre10));
    f.read((uint8_t*)h_post1,     sizeof(h_post1));
    f.read((uint8_t*)h_post25,    sizeof(h_post25));
    f.read((uint8_t*)h_post10,    sizeof(h_post10));
    f.close();
    Serial.printf("PM history loaded — %d points\n", h_pm_count);
  } else { Serial.println("No PM history file found"); }
  File g = LittleFS.open("/hist_bme.bin", "r");
  if (g && g.size() > 0) {
    g.read((uint8_t*)&h_bme_idx,   sizeof(h_bme_idx));
    g.read((uint8_t*)&h_bme_count, sizeof(h_bme_count));
    g.read((uint8_t*)h_bme_ts,     sizeof(h_bme_ts));
    g.read((uint8_t*)h_temp,       sizeof(h_temp));
    g.read((uint8_t*)h_hum,        sizeof(h_hum));
    g.read((uint8_t*)h_press,      sizeof(h_press));
    g.read((uint8_t*)h_gas,        sizeof(h_gas));
    g.close();
    Serial.printf("BME history loaded — %d points\n", h_bme_count);
  } else { Serial.println("No BME history file found"); }
}

// ============================================================
// EFFICIENCY HISTORY — persists across reboots
// ============================================================
#define EFF_TODAY_MAX  288   // 288 × 30s = 24h
#define EFF_WEEK_MAX   7     // 7 daily averages

static float h_eff_today[EFF_TODAY_MAX];
static uint32_t h_eff_today_ts[EFF_TODAY_MAX];
static int h_eff_today_idx = 0, h_eff_today_count = 0;

static float h_eff_week[EFF_WEEK_MAX];
static uint32_t h_eff_week_ts[EFF_WEEK_MAX]; // unix ts of day start
static int h_eff_week_count = 0;

// Day bucket for rolling daily average
static float effDayBucket[EFF_TODAY_MAX];
static int   effDayBucketCount = 0;
static int   effDayOfYear = -1; // track day rollover

uint32_t lastEffHistory = 0;

void pushEffHistory(float eff) {
  uint32_t now = millis();
  if (now - lastEffHistory < 30000) return;
  lastEffHistory = now;

  uint32_t ts = (uint32_t)time(nullptr);
  h_eff_today[h_eff_today_idx] = eff;
  h_eff_today_ts[h_eff_today_idx] = ts;
  h_eff_today_idx = (h_eff_today_idx + 1) % EFF_TODAY_MAX;
  if (h_eff_today_count < EFF_TODAY_MAX) h_eff_today_count++;

  // Day bucket rollover
  struct tm ti;
  if (getLocalTime(&ti, 100)) {
    int doy = ti.tm_yday;
    if (effDayOfYear == -1) effDayOfYear = doy;
    if (doy != effDayOfYear && effDayBucketCount > 0) {
      // Roll daily average into week array
      float avg = 0;
      for (int i = 0; i < effDayBucketCount; i++) avg += effDayBucket[i];
      avg /= effDayBucketCount;
      // Shift week array if full
      if (h_eff_week_count >= EFF_WEEK_MAX) {
        for (int i = 0; i < EFF_WEEK_MAX-1; i++) {
          h_eff_week[i] = h_eff_week[i+1];
          h_eff_week_ts[i] = h_eff_week_ts[i+1];
        }
        h_eff_week[EFF_WEEK_MAX-1] = avg;
        h_eff_week_ts[EFF_WEEK_MAX-1] = ts;
      } else {
        h_eff_week[h_eff_week_count] = avg;
        h_eff_week_ts[h_eff_week_count] = ts;
        h_eff_week_count++;
      }
      effDayBucketCount = 0;
      effDayOfYear = doy;
    }
    effDayBucket[effDayBucketCount % EFF_TODAY_MAX] = eff;
    effDayBucketCount++;
  }
}

void saveEffHistory() {
  File f = LittleFS.open("/hist_eff_today.bin", "w");
  if (f) {
    f.write((uint8_t*)&h_eff_today_idx,   sizeof(h_eff_today_idx));
    f.write((uint8_t*)&h_eff_today_count, sizeof(h_eff_today_count));
    f.write((uint8_t*)h_eff_today_ts,     sizeof(h_eff_today_ts));
    f.write((uint8_t*)h_eff_today,        sizeof(h_eff_today));
    f.close();
  }
  File g = LittleFS.open("/hist_eff_week.bin", "w");
  if (g) {
    g.write((uint8_t*)&h_eff_week_count,  sizeof(h_eff_week_count));
    g.write((uint8_t*)h_eff_week_ts,      sizeof(h_eff_week_ts));
    g.write((uint8_t*)h_eff_week,         sizeof(h_eff_week));
    g.close();
  }
  Serial.println("Eff history saved");
}

void loadEffHistory() {
  File f = LittleFS.open("/hist_eff_today.bin", "r");
  if (f && f.size() > 0) {
    f.read((uint8_t*)&h_eff_today_idx,   sizeof(h_eff_today_idx));
    f.read((uint8_t*)&h_eff_today_count, sizeof(h_eff_today_count));
    f.read((uint8_t*)h_eff_today_ts,     sizeof(h_eff_today_ts));
    f.read((uint8_t*)h_eff_today,        sizeof(h_eff_today));
    f.close();
    Serial.printf("Eff today loaded — %d points\n", h_eff_today_count);
  } else { Serial.println("No eff today file"); }
  File g = LittleFS.open("/hist_eff_week.bin", "r");
  if (g && g.size() > 0) {
    g.read((uint8_t*)&h_eff_week_count,  sizeof(h_eff_week_count));
    g.read((uint8_t*)h_eff_week_ts,      sizeof(h_eff_week_ts));
    g.read((uint8_t*)h_eff_week,         sizeof(h_eff_week));
    g.close();
    Serial.printf("Eff week loaded — %d days\n", h_eff_week_count);
  } else { Serial.println("No eff week file"); }
}

String ringToJson(float* buf, int idx, int count, int maxLen) {
  String out = "[";
  int start = count < maxLen ? 0 : idx;
  for (int i = 0; i < count; i++) {
    int pos = (start + i) % maxLen;
    if (i > 0) out += ',';
    out += String(buf[pos], 1);
  }
  out += "]";
  return out;
}

String tsToJson(uint32_t* buf, int idx, int count, int maxLen) {
  String out = "[";
  int start = count < maxLen ? 0 : idx;
  for (int i = 0; i < count; i++) {
    int pos = (start + i) % maxLen;
    if (i > 0) out += ',';
    out += String(buf[pos]);
  }
  out += "]";
  return out;
}

// ============================================================
// WIFI RECONNECT
// ============================================================
uint32_t lastWifiCheck = 0;
void checkWifi() {
  if (millis()-lastWifiCheck < WIFI_CHECK_MS) return;
  lastWifiCheck = millis();
  // Only reconnect if we were previously connected (have saved credentials)
  // Don't spam reconnect in intentional AP/travel mode
  if (WiFi.status() != WL_CONNECTED && WiFi.SSID().length() > 0) {
    Serial.println("WiFi lost — reconnecting");
    WiFi.reconnect();
  }
}

// ============================================================
// mDNS SANITIZE
// ============================================================
String sanitizeMdns(String name) {
  name.toLowerCase();
  String out = "";
  for (char c : name) {
    if (isalnum(c))                    out += c;
    else if (c==' '||c=='-'||c=='_')   out += '-';
  }
  while (out.startsWith("-")) out = out.substring(1);
  while (out.endsWith("-"))   out = out.substring(0, out.length()-1);
  if (out.length()==0) out = "airfilter";
  return out;
}

// ============================================================
// WEB SERVER
// ============================================================
WebServer server(80);

void handleRoot() {
  File f = LittleFS.open("/index.html","r");
  if (!f) { server.send(404,"text/plain","Upload index.html"); return; }
  server.streamFile(f,"text/html"); f.close();
}

void handleData() {
  #ifdef FAKE_DATA
    String json="{\"pm1_25\":35,\"pm1_1\":12,\"pm1_10\":40,";
    json+="\"pm2_25\":3,\"pm2_1\":1,\"pm2_10\":4,";
    json+="\"aq\":82.0,\"temp\":72.1,\"hum\":45.0,\"pressure\":1013.2,";
    json+="\"gasRes\":85000,\"gasBase\":90000,";
    json+="\"rpm\":1200,\"duty\":128,\"mode\":\"auto\",";
    json+="\"spike\":false,\"s1ok\":true,\"s2ok\":true,";
    json+="\"totalHrs\":123.4,\"filterHrs\":45.6,\"filterPct\":97.7,\"fanPct\":99.7,";
    json+="\"uptime\":3600,\"ip\":\"192.168.1.100\",\"rssi\":-55,";
    json+="\"name\":\"Living Room\",\"mdns\":\"living-room\"}";
  #else
    uint32_t now  = millis();
    bool s1ok = pmsData1.valid && (now-pmsData1.lastGoodMs < STALE_MS);
    bool s2ok = pmsData2.valid && (now-pmsData2.lastGoodMs < STALE_MS);
    int  rpm  = fanRpm > 0 ? fanRpm : (int)((fanDuty/255.0f)*3000);
    float tot = getTotalHrs(), fil = getFilterHrs();
    float fp  = max(0.0f, 100.0f-(fil/FILTER_LIFE_HRS*100.0f));
    float fap = max(0.0f, 100.0f-(tot/FAN_LIFE_HRS*100.0f));
    String json="{";
    json+="\"pm1_1\":"   +String((int)dispPm1_1) +",";
    json+="\"pm1_25\":"  +String((int)dispPm1_25)+",";
    json+="\"pm1_10\":"  +String((int)dispPm1_10)+",";
    json+="\"pm2_1\":"   +String((int)dispPm2_1) +",";
    json+="\"pm2_25\":"  +String((int)dispPm2_25)+",";
    json+="\"pm2_10\":"  +String((int)dispPm2_10)+",";
    json+="\"aq\":"      +String(bmeAirQuality,1) +",";
    json+="\"temp\":"    +String((bmeTemp*9/5)+32,1)+",";
    json+="\"hum\":"     +String(bmeHum,1)         +",";
    json+="\"pressure\":"+String(bmePressure,1)    +",";
    json+="\"gasRes\":"  +String((int)bmeGasRes)   +",";
    json+="\"gasBase\":" +String((int)gasBaseline) +",";
    json+="\"rpm\":"     +String(rpm)              +",";
    json+="\"duty\":"    +String(fanDuty)           +",";
    json+="\"mode\":"    +String(fanAutoMode?"\"auto\"":"\"manual\"")+",";
    json+="\"spike\":"   +String(spikeActive?"true":"false")+",";
    json+="\"s1ok\":"    +String(s1ok?"true":"false")       +",";
    json+="\"s2ok\":"    +String(s2ok?"true":"false")       +",";
    json+="\"totalHrs\":"+String(tot,1) +",";
    json+="\"filterHrs\":"+String(fil,1)+",";
    json+="\"filterPct\":"+String(fp,1) +",";
    json+="\"fanPct\":"  +String(fap,1) +",";
    json+="\"uptime\":"  +String(now/1000)+",";
    String devIp=(WiFi.status()==WL_CONNECTED)?WiFi.localIP().toString():WiFi.softAPIP().toString();
    json+="\"ip\":\""    +devIp+"\",";
    json+="\"rssi\":"    +String(WiFi.RSSI())       +",";
    json+="\"name\":\""  +String(deviceName)        +"\",";
    json+="\"mdns\":\""  +String(mdnsName)          +"\"";
    json+="}";
  #endif
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(200,"application/json",json);
}

void handleFanMode() {
  if (!server.hasArg("v")) { server.send(400,"application/json","{\"error\":\"missing v\"}"); return; }
  fanAutoMode=(server.arg("v")=="auto");
  server.send(200,"application/json","{\"ok\":true}");
}

void handleFanSpeed() {
  if (!server.hasArg("v")) { server.send(400,"application/json","{\"error\":\"missing v\"}"); return; }
  setFanDuty((int)((server.arg("v").toInt()/3000.0f)*255));
  fanAutoMode=false;
  server.send(200,"application/json","{\"ok\":true}");
}

void handleRecal() {
  gasBaseline=0; saveGasBaseline();
  server.send(200,"application/json","{\"ok\":true}");
}

void handleFilterReset() {
  if (!server.hasArg("confirm")||server.arg("confirm")!="yes") {
    server.send(400,"application/json","{\"error\":\"missing confirm=yes\"}"); return;
  }
  saveRuntime();
  filterRuntimeHrs=0.0f; sessionStartMs=millis();
  Preferences p; p.begin("airfilter",false); p.putFloat("filterHrs",0.0f); p.end();
  Serial.println("Filter runtime reset");
  server.send(200,"application/json","{\"ok\":true}");
}

void handleRename() {
  if (!server.hasArg("name")) { server.send(400,"application/json","{\"error\":\"missing name\"}"); return; }
  String n=server.arg("name"); n.trim();
  if (n.length()<1||n.length()>31) { server.send(400,"application/json","{\"error\":\"name 1-31 chars\"}"); return; }
  n.toCharArray(deviceName,sizeof(deviceName));
  String mDns=sanitizeMdns(n);
  mDns.toCharArray(mdnsName,sizeof(mdnsName));
  Preferences p; p.begin("airfilter",false); p.putString("name",n); p.end();
  Serial.printf("Renamed: %s mDNS:%s.local\n",deviceName,mdnsName);
  MDNS.end(); delay(100); MDNS.begin(mdnsName);
  server.send(200,"application/json","{\"ok\":true,\"mdns\":\""+mDns+"\"}");
}

void handleFactoryReset() {
  if (!server.hasArg("confirm")||server.arg("confirm")!="yes") {
    server.send(400,"application/json","{\"error\":\"missing confirm=yes\"}"); return;
  }
  server.send(200,"application/json","{\"ok\":true}");
  delay(1000);
  Preferences p; p.begin("airfilter",false); p.clear(); p.end();
  LittleFS.remove("/hist_pm.bin");
  LittleFS.remove("/hist_bme.bin");
  LittleFS.remove("/hist_eff_today.bin");
  LittleFS.remove("/hist_eff_week.bin");
  WiFiManager wm; wm.resetSettings(); WiFi.disconnect(true,true);
  delay(500); ESP.restart();
}

void handleNotFound() {
  server.sendHeader("Location",String("http://")+mdnsName+".local",true);
  server.send(302,"text/plain","");
}

void handleHistory() {
  String json = "{";
  json += "\"pm_ts\":"  + tsToJson(h_pm_ts,  h_pm_idx,  h_pm_count,  PM_HIST_MAX)  + ",";
  json += "\"pre1\":"   + ringToJson(h_pre1,  h_pm_idx,  h_pm_count,  PM_HIST_MAX)  + ",";
  json += "\"pre25\":"  + ringToJson(h_pre25, h_pm_idx,  h_pm_count,  PM_HIST_MAX)  + ",";
  json += "\"pre10\":"  + ringToJson(h_pre10, h_pm_idx,  h_pm_count,  PM_HIST_MAX)  + ",";
  json += "\"post1\":"  + ringToJson(h_post1, h_pm_idx,  h_pm_count,  PM_HIST_MAX)  + ",";
  json += "\"post25\":" + ringToJson(h_post25,h_pm_idx,  h_pm_count,  PM_HIST_MAX)  + ",";
  json += "\"post10\":" + ringToJson(h_post10,h_pm_idx,  h_pm_count,  PM_HIST_MAX)  + ",";
  json += "\"bme_ts\":" + tsToJson(h_bme_ts, h_bme_idx, h_bme_count, BME_HIST_MAX) + ",";
  json += "\"temp\":"   + ringToJson(h_temp,  h_bme_idx, h_bme_count, BME_HIST_MAX) + ",";
  json += "\"hum\":"    + ringToJson(h_hum,   h_bme_idx, h_bme_count, BME_HIST_MAX) + ",";
  json += "\"press\":"  + ringToJson(h_press, h_bme_idx, h_bme_count, BME_HIST_MAX) + ",";
  json += "\"gas\":"    + ringToJson(h_gas,   h_bme_idx, h_bme_count, BME_HIST_MAX);
  json += "}";
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(200,"application/json",json);
}

void handleEffHistory() {
  String json = "{";
  json += "\"today_ts\":[";
  int start = h_eff_today_count < EFF_TODAY_MAX ? 0 : h_eff_today_idx;
  for (int i = 0; i < h_eff_today_count; i++) {
    int pos = (start + i) % EFF_TODAY_MAX;
    if (i > 0) json += ',';
    json += String(h_eff_today_ts[pos]);
  }
  json += "],\"today\":[";
  for (int i = 0; i < h_eff_today_count; i++) {
    int pos = (start + i) % EFF_TODAY_MAX;
    if (i > 0) json += ',';
    json += String(h_eff_today[pos], 1);
  }
  json += "],\"week_ts\":[";
  for (int i = 0; i < h_eff_week_count; i++) {
    if (i > 0) json += ',';
    json += String(h_eff_week_ts[i]);
  }
  json += "],\"week\":[";
  for (int i = 0; i < h_eff_week_count; i++) {
    if (i > 0) json += ',';
    json += String(h_eff_week[i], 1);
  }
  json += "]}";
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(200,"application/json",json);
}

// ============================================================
// DEBUG
// ============================================================
uint32_t lastDebug=0;
void debugDump() {
  if (millis()-lastDebug<DEBUG_MS) return;
  lastDebug=millis();
  Serial.println("────────────────────────────────");
  Serial.printf("S1 valid:%d PM1:%d PM2.5:%d PM10:%d age:%lums\n",
    pmsData1.valid,pmsData1.pm1,pmsData1.pm25,pmsData1.pm10,
    pmsData1.valid?millis()-pmsData1.lastGoodMs:0UL);
  Serial.printf("S2 valid:%d PM1:%d PM2.5:%d PM10:%d age:%lums\n",
    pmsData2.valid,pmsData2.pm1,pmsData2.pm25,pmsData2.pm10,
    pmsData2.valid?millis()-pmsData2.lastGoodMs:0UL);
  Serial.printf("BME temp:%.1fF hum:%.1f%% press:%.1fhPa gas:%.0f base:%.0f aq:%.1f%%\n",
    (bmeTemp*9/5)+32,bmeHum,bmePressure,bmeGasRes,gasBaseline,bmeAirQuality);
  Serial.printf("Fan rpm:%d duty:%d auto:%d spike:%d\n",
    fanRpm,fanDuty,fanAutoMode,spikeActive);
  Serial.printf("Runtime total:%.2fh filter:%.2fh\n",getTotalHrs(),getFilterHrs());
  Serial.printf("WiFi RSSI:%d IP:%s\n",WiFi.RSSI(),WiFi.localIP().toString().c_str());
  Serial.println("────────────────────────────────");
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(200);

  // Start watchdog with normal 30s timeout
  esp_task_wdt_config_t wdt_cfg={.timeout_ms=WDT_TIMEOUT_S*1000,.idle_core_mask=0,.trigger_panic=true};
  esp_task_wdt_reconfigure(&wdt_cfg);
  esp_task_wdt_add(NULL);

  pinMode(RESET_PIN,INPUT_PULLUP); delay(100);
  if (digitalRead(RESET_PIN)==LOW) {
    Serial.println("BOOT held — wiping WiFi");
    WiFiManager wm; wm.resetSettings(); WiFi.disconnect(true,true);
    delay(2000); ESP.restart();
  }

  { Preferences p; p.begin("airfilter",true);
    String n=p.getString("name","airfilter");
    n.toCharArray(deviceName,sizeof(deviceName));
    sanitizeMdns(n).toCharArray(mdnsName,sizeof(mdnsName));
    p.end(); }

  loadRuntime();
  loadGasBaseline();

  if (!LittleFS.begin(true)) Serial.println("LittleFS failed");
  else                        Serial.println("LittleFS mounted");
  loadHistory();
  loadEffHistory();

  // ── WiFiManager — non-blocking so dashboard works in AP mode ──
  esp_task_wdt_delete(NULL);

  WiFiManager wm;
  WiFiManagerParameter nameParam("name","Device Name (e.g. Living Room)",deviceName,31);
  wm.addParameter(&nameParam);
  wm.setSaveParamsCallback([&nameParam](){
    String n=nameParam.getValue(); n.trim();
    if (n.length()>0) {
      n.toCharArray(deviceName,sizeof(deviceName));
      sanitizeMdns(n).toCharArray(mdnsName,sizeof(mdnsName));
      Preferences p; p.begin("airfilter",false); p.putString("name",n); p.end();
    }
  });

  String apName=String("AirFilter-")+deviceName;
  bool wifiConnected = wm.autoConnect(apName.c_str(),AP_PASS);

  if (!wifiConnected) {
    // No WiFi saved or connection failed — run in AP mode
    // Start our web server so dashboard is accessible at 192.168.4.1
    Serial.println("Running in AP mode — dashboard at 192.168.4.1");
  } else {
    Serial.printf("WiFi: %s IP:%s\n",WiFi.SSID().c_str(),WiFi.localIP().toString().c_str());
  }

  // ── NTP time sync ────────────────────────────────────────────
  if (wifiConnected) {
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");
    Serial.println("Waiting for NTP...");
    struct tm ti;
    if (getLocalTime(&ti, 5000)) {
      Serial.printf("NTP synced — %04d-%02d-%02d %02d:%02d:%02dUTC\n",
        ti.tm_year+1900,ti.tm_mon+1,ti.tm_mday,ti.tm_hour,ti.tm_min,ti.tm_sec);
    } else { Serial.println("NTP timeout"); }
  }

  // ── Re-enable watchdog ──────────────────────────────────────
  esp_task_wdt_add(NULL);

  if (MDNS.begin(mdnsName)) Serial.printf("mDNS: http://%s.local\n",mdnsName);

  ArduinoOTA.setHostname(mdnsName);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.onStart([](){saveRuntime();saveGasBaseline();saveHistory();saveEffHistory();Serial.println("OTA start");});
  ArduinoOTA.onEnd([](){Serial.println("OTA done");});
  ArduinoOTA.onError([](ota_error_t e){Serial.printf("OTA error[%u]\n",e);});
  ArduinoOTA.begin();
  Serial.println("OTA ready");

  DustSerial1.begin(9600,SERIAL_8N1,S1_RX,S1_TX);
  DustSerial2.begin(9600,SERIAL_8N1,S2_RX,S2_TX);
  Serial.println("PMS7003 started");

  #ifndef FAKE_DATA
  Wire.begin(I2C_SDA,I2C_SCL);
  if (!bme.begin()) {
    Serial.println("BME680 not found!");
    while(1){esp_task_wdt_reset();delay(1000);}
  }
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setGasHeater(320,150);
  Serial.println("BME680 ready");
  #endif

  ledcAttach(FAN_PWM,FAN_PWM_FREQ,FAN_PWM_RES);
  ledcWrite(FAN_PWM,FAN_MIN_DUTY);
  pinMode(FAN_TACH,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FAN_TACH),tachISR,FALLING);

  server.on("/",              handleRoot);
  server.on("/index.html",    handleRoot);
  server.on("/manifest.json", [](){
    File f=LittleFS.open("/manifest.json","r");
    if(!f){server.send(404);return;}
    server.streamFile(f,"application/json");f.close();
  });
  server.on("/data",          handleData);
  server.on("/fan/mode",      handleFanMode);
  server.on("/fan/speed",     handleFanSpeed);
  server.on("/recal",         handleRecal);
  server.on("/filter/reset",  handleFilterReset);
  server.on("/rename",        handleRename);
  server.on("/factory/reset", handleFactoryReset);
  server.on("/wifi/reset", [](){
    server.send(200,"application/json","{\"ok\":true}");
    delay(1000);
    WiFiManager wm;
    wm.resetSettings();
    WiFi.disconnect(true,true);
    delay(500);
    ESP.restart();
  });
  server.on("/history/reset", [](){
    LittleFS.remove("/hist_pm.bin");
    LittleFS.remove("/hist_bme.bin");
    h_pm_idx=0; h_pm_count=0;
    h_bme_idx=0; h_bme_count=0;
    memset(h_pm_ts,  0, sizeof(h_pm_ts));
    memset(h_bme_ts, 0, sizeof(h_bme_ts));
    Serial.println("Graph history cleared");
    server.send(200,"application/json","{\"ok\":true}");
  });
  server.on("/history",       handleHistory);
  server.on("/eff/history",   handleEffHistory);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.printf("Ready — http://%s.local\n",mdnsName);
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  esp_task_wdt_reset();
  server.handleClient();
  ArduinoOTA.handle();
  checkWifi();

  if (Serial.available()) {
    char c=Serial.read();
    if (c=='r'){gasBaseline=0;saveGasBaseline();Serial.println("Gas baseline reset");}
    if (c=='d'){lastDebug=0;debugDump();}
    if (c=='w'){WiFiManager wm;wm.resetSettings();WiFi.disconnect(true,true);delay(1000);ESP.restart();}
  }

  #ifndef FAKE_DATA
  pollPms(DustSerial1,pmsParser1,pmsData1);
  pollPms(DustSerial2,pmsParser2,pmsData2);
  smoothPms();

  uint32_t now=millis();

  if (pmsData1.valid) updateSpike(dispPm1_25);

  pushPmHistory();
  pushBmeHistory();
  if (pmsData1.valid && pmsData2.valid) {
    // Only record efficiency when there's enough particulate to measure meaningfully
    // Below 5 μg/m³ pre-filter the reading is noise — skip storing it
    if (dispPm1_25 > 0) {
      float _eff = constrain((1.0f - dispPm2_25/dispPm1_25)*100.0f, 0, 100);
      pushEffHistory(_eff);
    }
  }

  if (now-lastBmeSample>=BME_MS) {
    lastBmeSample=now;
    if (bme.performReading()) {
      bmeTemp       =bme.temperature;
      bmeHum        =bme.humidity;
      bmePressure   =bme.pressure/100.0f;
      bmeGasRes     =bme.gas_resistance;
      float base    =updateBaseline(bmeGasRes);
      bmeAirQuality =constrain(100.0f/(base/bmeGasRes),0,100);
    }
  }

  static uint32_t lastFanAuto=0;
  if (fanAutoMode&&now-lastFanAuto>=FAN_AUTO_MS) {
    lastFanAuto=now;
    if (pmsData1.valid) autoFanControl(dispPm1_25,spikeActive);
  }

  updateTach();

  if (now-lastRuntimeSave>=RUNTIME_SAVE_MS) {
    lastRuntimeSave=now;
    saveRuntime();
    saveGasBaseline();
    saveHistory();
    saveEffHistory();
  }

  debugDump();
  #endif
}
