#include <time.h>
#include <Preferences.h>
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
#include <LittleFS.h>
#include <Wire.h>
#include <Adafruit_BME680.h>
#include <HardwareSerial.h>
#include <ArduinoOTA.h>
#include <esp_task_wdt.h>
#include <Update.h>
#include <ArduinoJson.h>
#include <NetBIOS.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <NetworkClientSecure.h>
#include <esp_flash.h>

// ============================================================
// CONFIG
// ============================================================
const char* AP_PASS         = "12345678";
const char* DEVICE_PREFIX   = "Airpure";   // used for both mDNS hostname and AP SSID
const char* OTA_PASS        = "airfilter2024";

// Firmware version. Bump this before tagging a release: the GitHub workflow
// refuses to publish a tag that doesn't match it, and the device compares it
// with the latest release to decide whether an update is available.
#define FW_VERSION "v7.1.3"
// Where the device looks for updates: github.com/<this>/releases/latest.
// The repo must be PUBLIC - a private repo's release files need a login,
// so the device gets a 404. Forks: change this to your own repo.
const char* OTA_GITHUB_REPO = "Vlottiz/AirPure";
const float FILTER_LIFE_HRS = 8760.0f;
const float FAN_LIFE_HRS    = 40000.0f;
const int   MAX_SAVED_NETS  = 3;
const int   MAX_FAIL_COUNT  = 3;

char deviceName[32] = "airfilter";
char mdnsName[40]   = "airpure-airfilter";   // network name in use (mDNS, DHCP, NetBIOS)
char customHost[32] = "";                    // user-chosen network name; empty = derive from deviceName
int  altitudeM      = 0;                     // elevation for the sea-level pressure / weather outlook

#define RESET_PIN 9
//#define FAKE_DATA

// ============================================================
// PINS
// ============================================================
// Sensor TX -> ESP RX.
// Port 1 is UART1 on GPIO3. Port 2 is UART2 on GPIO4, which only works on that
// pin, so never swap these two defines to change sensor roles - set the
// "Swap pre / post" option on the dashboard's Device tab instead (pmSwap).
#define S1_RX     3
#define S1_TX    -1
#define S2_RX     4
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
#define HIST_SAVE_MS     300000UL   // graph history files: 5 min (they only change every 30 s-5 min; saves flash wear)
#define DEBUG_MS         2000UL
#define WIFI_CHECK_MS    30000UL
#define WDT_TIMEOUT_S    30

// ============================================================
// PMS7003 STRUCTS — declared first
// ============================================================
struct PmsData {
  uint16_t pm1       = 0;
  uint16_t pm25      = 0;
  uint16_t pm10      = 0;
  bool     valid      = false;
  uint32_t lastGoodMs = 0;
};

struct PmsParser {
  uint8_t  buf[32];
  uint8_t  idx = 0;
  uint32_t rawBytes = 0;   // total bytes ever seen on this port
};

// ============================================================
// SAVED WIFI NETWORKS
// ============================================================
struct SavedNet {
  String ssid;
  String pass;
  int    failCount;
};

SavedNet savedNets[MAX_SAVED_NETS];
int      savedNetCount   = 0;
bool     travelMode      = false;
bool     wifiConnected   = false;
int      connectedNetIdx = -1;

// ============================================================
// WATCHDOG HELPERS
// Must sit below the structs above — Arduino's auto-prototype generator
// emits every function prototype before the first function definition in
// the file, so defining functions earlier would break those forward refs.
// ============================================================
// The loop task is unsubscribed from the WDT during long blocking operations
// (WiFi scan/connect). Calling esp_task_wdt_reset() while unsubscribed spams
// "task not found", so all WDT access goes through these guards.
bool wdtSubscribed = false;

inline void wdtAdd()    { if (!wdtSubscribed) { esp_task_wdt_add(NULL);    wdtSubscribed = true;  } }
inline void wdtDelete() { if ( wdtSubscribed) { esp_task_wdt_delete(NULL); wdtSubscribed = false; } }
inline void wdtReset()  { if ( wdtSubscribed)   esp_task_wdt_reset(); }

// Escapes a string for use inside a JSON "..." value. Wi-Fi names and device
// names can contain quotes or backslashes, which would otherwise break /data.
String jsonEsc(const String& in) {
  String out; out.reserve(in.length() + 4);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else if ((uint8_t)c < 0x20) { char b[7]; snprintf(b, sizeof(b), "\\u%04x", (uint8_t)c); out += b; }
    else out += c;
  }
  return out;
}

bool startMdns();   // defined further down, used by checkWifi()
bool mdnsStarted   = false;
uint8_t mdnsFailCount = 0;

// mDNS periodic re-announce — the ESP32 responder can quietly stop answering
uint32_t lastMdnsRefresh = 0;
#define MDNS_REFRESH_MS  300000UL   // re-register every 5 minutes

// Captive portal DNS — answers every DNS query with our own IP while in AP mode.
// This is what makes phones/laptops auto-pop the "Sign in to network" page.
DNSServer dnsServer;
bool      dnsRunning = false;
#define DNS_PORT 53

// Deferred connect flags — declared early so all handlers can use them
bool     pendingConnect      = false;
int      lastWifiResult      = -1;
uint8_t  lastWifiReason      = 0;     // router's disconnect reason from the last attempt (shown in /data)    // WiFi.status() from the last connect attempt (shown in /data)
String   pendingConnectSsid  = "";
String   pendingConnectPass  = "";
int      pendingConnectIdx   = -1;
bool     pendingAutoConnect  = false; // set when travel mode is turned OFF

void loadWifiConfig() {
  Preferences p;
  p.begin("wificfg", true);
  travelMode = p.getBool("travel", false);
  String json = p.getString("nets", "[]");
  p.end();
  StaticJsonDocument<1024> doc;
  if (deserializeJson(doc, json) == DeserializationError::Ok) {
    savedNetCount = 0;
    for (JsonObject obj : doc.as<JsonArray>()) {
      if (savedNetCount >= MAX_SAVED_NETS) break;
      savedNets[savedNetCount].ssid      = obj["s"].as<String>();
      savedNets[savedNetCount].pass      = obj["p"].as<String>();
      savedNets[savedNetCount].failCount = obj["f"] | 0;
      savedNetCount++;
    }
  }
  Serial.printf("WiFi config loaded — %d nets, travel:%d\n", savedNetCount, travelMode);
}

void saveWifiConfig() {
  StaticJsonDocument<1024> doc;
  JsonArray arr = doc.to<JsonArray>();
  for (int i = 0; i < savedNetCount; i++) {
    JsonObject obj = arr.createNestedObject();
    obj["s"] = savedNets[i].ssid;
    obj["p"] = savedNets[i].pass;
    obj["f"] = savedNets[i].failCount;
  }
  String json;
  serializeJson(doc, json);
  Preferences p;
  p.begin("wificfg", false);
  p.putBool("travel", travelMode);
  p.putString("nets", json);
  p.end();
}

int upsertNetwork(const String& ssid, const String& pass) {
  for (int i = 0; i < savedNetCount; i++) {
    if (savedNets[i].ssid == ssid) {
      savedNets[i].pass      = pass;
      savedNets[i].failCount = 0;
      saveWifiConfig();
      return i;
    }
  }
  if (savedNetCount < MAX_SAVED_NETS) {
    savedNets[savedNetCount] = {ssid, pass, 0};
    int idx = savedNetCount++;
    saveWifiConfig();
    return idx;
  }
  int worst = 0;
  for (int i = 1; i < savedNetCount; i++) {
    if (savedNets[i].failCount > savedNets[worst].failCount) worst = i;
  }
  savedNets[worst] = {ssid, pass, 0};
  saveWifiConfig();
  return worst;
}

void removeNetwork(int idx) {
  if (idx < 0 || idx >= savedNetCount) return;
  for (int i = idx; i < savedNetCount - 1; i++) savedNets[i] = savedNets[i+1];
  savedNetCount--;
  saveWifiConfig();
  Serial.printf("Network removed, %d remaining\n", savedNetCount);
}

void incrementFail(int idx) {
  if (idx < 0 || idx >= savedNetCount) return;
  savedNets[idx].failCount++;
  Serial.printf("Fail count for '%s': %d/%d\n",
    savedNets[idx].ssid.c_str(), savedNets[idx].failCount, MAX_FAIL_COUNT);
  if (savedNets[idx].failCount >= MAX_FAIL_COUNT) {
    Serial.printf("Auto-removing '%s' after %d failures\n",
      savedNets[idx].ssid.c_str(), MAX_FAIL_COUNT);
    removeNetwork(idx);
  } else {
    saveWifiConfig();
  }
}

// ============================================================
// WIFI CONNECT / AP
// ============================================================
String apSSID() { return String(DEVICE_PREFIX) + "-" + deviceName; }

void startAP() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(apSSID().c_str(), AP_PASS);
  wifiConnected   = false;
  connectedNetIdx = -1;
  // Wildcard DNS so any hostname resolves to us — triggers the captive portal
  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
  dnsRunning = true;
  Serial.printf("AP started — SSID: %s  IP: %s  (captive portal active)\n",
    apSSID().c_str(), WiFi.softAPIP().toString().c_str());
}

void stopDns() {
  if (dnsRunning) { dnsServer.stop(); dnsRunning = false; }
}

// Result codes stored in lastWifiResult (shown as "wifiResult" in /data):
//   standard WiFi.status(): 0 idle (never started), 1 network not found,
//   3 connected, 4 rejected (password / WPA3), 5 lost, 6 dropped / timeout
//   10 = password length invalid (WPA needs 8-63 chars) - never sent
//   11 = WiFi.begin() refused to start
bool tryConnect(const String& ssid, const String& pass, uint32_t timeoutMs = 20000) {
  Serial.printf("Connecting to '%s' (pass %u chars)...\n", ssid.c_str(), pass.length());
  if (pass.length() > 0 && (pass.length() < 8 || pass.length() > 63)) {
    lastWifiResult = 10;
    Serial.println("WiFi: password must be 8-63 characters");
    return false;
  }
  lastWifiReason = 0;
  stopDns();          // captive portal only belongs in AP mode
  // Tear the hotspot down fully before switching to station mode. Going
  // straight from AP to STA and calling begin() at once can leave the driver
  // mid-switch, so begin() is ignored and the status sits at 0 (idle).
  WiFi.softAPdisconnect(true);
  WiFi.disconnect(true);
  delay(200);
  // DHCP hostname: what the router lists and, on routers that register client
  // names in their DNS (ASUS, most dnsmasq-based ones), what http://<name> finds.
  // Must be set before the station interface starts and before DHCP runs.
  WiFi.setHostname(mdnsName);
  WiFi.mode(WIFI_STA);
  WiFi.STA.setHostname(mdnsName);
  delay(200);
  // Modem sleep parks the radio between beacons. Unicast is buffered by the AP,
  // but multicast is not — and mDNS is entirely multicast, so power save makes
  // the .local address resolve intermittently. Keep the radio awake.
  WiFi.setSleep(false);

  for (int attempt = 0; attempt < 2; attempt++) {
    wl_status_t b = WiFi.begin(ssid.c_str(), pass.c_str());
    Serial.printf("WiFi.begin -> %d\n", b);
    if (b == WL_CONNECT_FAILED) { lastWifiResult = 11; return false; }
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < timeoutMs) {
      wdtReset();
      delay(200);
      // Still idle after 4s means begin() never kicked off - try once more.
      if (attempt == 0 && WiFi.status() == WL_IDLE_STATUS && millis() - start > 4000) break;
    }
    if (WiFi.status() != WL_IDLE_STATUS) break;
    Serial.println("WiFi: still idle, retrying begin()");
    WiFi.disconnect(true); delay(200);
  }
  lastWifiResult = WiFi.status();
  Serial.printf("WiFi result for '%s': %d  reason: %u\n", ssid.c_str(), lastWifiResult, lastWifiReason);
  return WiFi.status() == WL_CONNECTED;
}

void bootConnect() {
  if (travelMode || savedNetCount == 0) {
    Serial.println(travelMode ? "Travel mode — starting AP" : "No saved networks — starting AP");
    startAP();
    return;
  }
  Serial.println("Scanning for saved networks...");
  int found = WiFi.scanNetworks();
  struct NetCandidate { int savedIdx; int rssi; };
  NetCandidate candidates[MAX_SAVED_NETS];
  int candCount = 0;
  for (int s = 0; s < found; s++) {
    String scannedSsid = WiFi.SSID(s);
    for (int n = 0; n < savedNetCount; n++) {
      if (savedNets[n].ssid == scannedSsid) {
        candidates[candCount++] = {n, WiFi.RSSI(s)};
        break;
      }
    }
  }
  WiFi.scanDelete();
  if (candCount == 0) { Serial.println("No saved networks in range — starting AP"); startAP(); return; }
  for (int i = 0; i < candCount - 1; i++) {
    for (int j = i + 1; j < candCount; j++) {
      if (candidates[j].rssi > candidates[i].rssi) {
        NetCandidate tmp = candidates[i]; candidates[i] = candidates[j]; candidates[j] = tmp;
      }
    }
  }
  for (int i = 0; i < candCount; i++) {
    int idx = candidates[i].savedIdx;
    if (tryConnect(savedNets[idx].ssid, savedNets[idx].pass)) {
      wifiConnected = true; connectedNetIdx = idx;
      savedNets[idx].failCount = 0; saveWifiConfig();
      Serial.printf("Connected: %s  IP: %s\n",
        savedNets[idx].ssid.c_str(), WiFi.localIP().toString().c_str());
      return;
    } else {
      incrementFail(idx);
    }
  }
  Serial.println("All candidates failed — starting AP");
  startAP();
}

uint32_t lastWifiCheck = 0;
void checkWifi() {
  if (millis() - lastWifiCheck < WIFI_CHECK_MS) return;
  lastWifiCheck = millis();
  if (wifiConnected && WiFi.status() != WL_CONNECTED) {
    Serial.println("WiFi lost — reconnecting");
    mdnsStarted = false;   // responder is gone with the connection
    if (connectedNetIdx >= 0 && connectedNetIdx < savedNetCount) {
      wdtDelete();
      bool ok = tryConnect(savedNets[connectedNetIdx].ssid, savedNets[connectedNetIdx].pass, 8000);
      wdtAdd();
      if (ok) {
        Serial.println("Reconnected");
        startMdns();   // mDNS is lost across a reconnect — re-advertise
      } else {
        incrementFail(connectedNetIdx);
        wifiConnected = false; connectedNetIdx = -1;
        startAP();
      }
    } else {
      wifiConnected = false; startAP();
    }
  }
}

// Builds the mDNS hostname: "airpure-<sanitised device name>"
// Result is always lowercase and safe for DNS — e.g. "airpure-living-room"
// Registers the mDNS hostname AND the HTTP service record.
// Without addService() some resolvers (Windows especially) won't return a result,
// which is why this must run *after* server.begin().
bool startMdns() {
  if (!wifiConnected) return false;
  // Only tear down if we actually started it before — calling MDNS.end() on a
  // responder that was never begun can wedge the stack so begin() then fails.
  if (mdnsStarted) { MDNS.end(); delay(50); }

  if (!MDNS.begin(mdnsName)) {
    mdnsStarted = false;
    mdnsFailCount++;
    Serial.printf("mDNS: begin failed (attempt %u)\n", mdnsFailCount);
    lastMdnsRefresh = millis() - MDNS_REFRESH_MS + 5000;  // retry in ~5s
    return false;
  }
  MDNS.addService("http", "tcp", 80);
  // Cast needed: deviceName is char[32], so without it all three
  // addServiceTxt() overloads are an equally good match and it's ambiguous.
  MDNS.addServiceTxt("http", "tcp", "device", (const char*)deviceName);
  // Re-advertise the Arduino OTA service: MDNS.end() above drops it, and without
  // it the IDE's network port has no port number and upload fails with
  // "invalid int value: '{upload.port.properties.port}'".
  MDNS.enableArduino(3232, true);
  mdnsStarted = true;
  mdnsFailCount = 0;
  lastMdnsRefresh = millis();
  Serial.printf("mDNS: http://%s.local\n", mdnsName);
  // NetBIOS: lets Windows resolve the bare name (first 15 characters).
  NBNS.end();
  NBNS.begin(mdnsName);
  return true;
}

String sanitizeMdns(String name) {
  name.toLowerCase(); String out = "";
  for (char c : name) {
    if (isalnum(c)) out += c;
    else if (c==' '||c=='-'||c=='_') out += '-';
  }
  while (out.startsWith("-")) out = out.substring(1);
  while (out.endsWith("-"))   out = out.substring(0, out.length()-1);
  if (out.length() == 0) out = "device";
  String prefix = String(DEVICE_PREFIX); prefix.toLowerCase();
  String full = prefix + "-" + out;
  if (full.length() > 38) full = full.substring(0, 38);   // keep inside mdnsName[40]
  return full;
}

// Cleans a user-chosen network name ("Vlottiz Airpure" -> "vlottiz-airpure").
// DNS names are case-insensitive, so it is stored lowercase. Returns "" when
// nothing usable is left or there is no letter (an all-digit name would be
// read by browsers as an IP address).
String sanitizeHost(String name) {
  name.trim(); name.toLowerCase();
  String out = "";
  for (char c : name) {
    if (isalnum((unsigned char)c)) out += c;
    else if ((c==' '||c=='-'||c=='_'||c=='.') && out.length() && !out.endsWith("-")) out += '-';
  }
  while (out.endsWith("-")) out.remove(out.length()-1);
  if (out.length() > 31) out = out.substring(0, 31);
  while (out.endsWith("-")) out.remove(out.length()-1);
  bool hasLetter = false;
  for (char c : out) if (isalpha((unsigned char)c)) hasLetter = true;
  return hasLetter ? out : String("");
}

// One name for everything: mDNS (<name>.local), the DHCP hostname the router
// sees (so routers that register client names answer http://<name>), NetBIOS
// (Windows answers http://<name> even when the router doesn't) and ArduinoOTA.
void applyHostName() {
  String h = customHost[0] ? String(customHost) : sanitizeMdns(String(deviceName));
  h.toCharArray(mdnsName, sizeof(mdnsName));
}

// ============================================================
// PMS7003
// ============================================================
// UART0 is the USB-bridge console on this board — do NOT use it for a sensor.
// Sensor 1 = UART1, sensor 2 = LP_UART (index 2), which is restricted to
// GPIO0-7 and is why S2_RX must stay in that range.
HardwareSerial DustSerial1(1);   // PM sensor 1 — pre-filter  (UART1)
HardwareSerial DustSerial2(2);   // PM sensor 2 — post-filter (LP_UART)

PmsData   pmsData1, pmsData2;
PmsParser pmsParser1, pmsParser2;

float dispPm1_25=0, dispPm1_1=0, dispPm1_10=0;
float dispPm2_25=0, dispPm2_1=0, dispPm2_10=0;
// One flag PER SENSOR. A single shared flag meant sensor 1 set it on its first
// frame, so sensor 2's own first frame already saw it as true and never got the
// alpha=1.0 snap-to-value. Sensor 2 then crept up from 0 over ~20 frames on
// every boot, which also logged a bogus ~100% efficiency while post sat near 0.
bool  seenData1 = false, seenData2 = false;

bool pollPms(HardwareSerial &port, PmsParser &p, PmsData &d) {
  while (port.available()) {
    uint8_t b = port.read();
    p.rawBytes++;   // diagnostic: counts every byte seen, valid frame or not
    if (p.idx==0 && b!=0x42) continue;
    if (p.idx==1 && b!=0x4D) { p.idx=0; continue; }
    p.buf[p.idx++] = b;
    if (p.idx == 32) {
      uint16_t cs = 0;
      for (int i = 0; i < 30; i++) cs += p.buf[i];
      uint16_t rx = (p.buf[30]<<8) | p.buf[31];
      p.idx = 0;
      if (cs == rx) {
        d.pm1  = (p.buf[4]<<8) | p.buf[5];
        d.pm25 = (p.buf[6]<<8) | p.buf[7];
        d.pm10 = (p.buf[8]<<8) | p.buf[9];
        d.valid = true; d.lastGoodMs = millis(); return true;
      }
    }
  }
  return false;
}

// Running sums between history writes, so each graph point is the MEAN of every
// reading in the window rather than one instantaneous sample. Averaging N
// samples cuts random scatter by about sqrt(N) — at ~1 frame/s over 30s that is
// roughly 5x less noise, with no real signal lost.
double   accPre1=0,  accPre25=0,  accPre10=0;   uint32_t accPreN=0;
double   accPost1=0, accPost25=0, accPost10=0;  uint32_t accPostN=0;

#define PM_EMA_ALPHA 0.15f   // fast value, drives auto fan + spike detection

// The dashboard's big number uses a true moving average rather than the EMA.
// An EMA never settles — it keeps chasing, so the rounded integer flickers
// between e.g. 9 and 10 forever. A mean over N samples does settle, and cuts
// scatter by about sqrt(N). 20 samples at ~1 frame/s is a 20-second window.
#define PM_AVG_N 20
struct Avg {
  float   buf[PM_AVG_N];
  uint8_t idx = 0, n = 0;
  void  push(float v){ buf[idx]=v; idx=(idx+1)%PM_AVG_N; if(n<PM_AVG_N) n++; }
  void  clear(){ idx=0; n=0; }
  float mean() const { if(!n) return 0; float t=0; for(uint8_t i=0;i<n;i++) t+=buf[i]; return t/n; }
};
Avg avgPre1, avgPre25, avgPre10, avgPost1, avgPost25, avgPost10;

// ── Sensor matching ───────────────────────────────────────────
// Two PM sensors never read identically. Because efficiency is a RATIO of pre
// to post, a systematic gain difference between them shows up directly as a
// wrong efficiency figure. Running both in the same air measures that gain so
// it can be divided out.
//
// Deliberately a gain, not an offset: optical counters differ proportionally,
// and a ratio-based calculation needs a ratio-based correction.
// Measured by least squares during calibration: post = slope*pre + intercept.
// Correcting needs BOTH terms. A gain alone is fine at high concentrations but
// badly wrong at low ones, where a few ug/m3 of zero offset is a large share of
// the reading - and a clean home sits at low concentrations nearly all the time.
float    pmMatchGain    = 1.0f;   // 1/slope
float    pmMatchOffset  = 0.0f;   // intercept, subtracted before scaling

// Sensor role swap. The two UARTs stay on their pins (GPIO3 on UART1, GPIO4 on
// UART2 - the second port only works on GPIO4), and this flag decides which
// port is treated as pre-filter and which as post-filter. Lets a unit that was
// wired the other way round be fixed from the dashboard instead of re-wiring.
bool     pmSwap         = false;
bool     matchCalActive = false;
uint32_t matchCalStart  = 0;
// running sums for the fit
double   mcX=0, mcY=0, mcXX=0, mcXY=0;
float    mcMin=1e9, mcMax=-1e9;
uint32_t mcLastSample=0, mcSkipped=0;
float    mcPrev=-1;              // previous pre sample, for the steadiness test
uint32_t matchN = 0;
char     matchCalMsg[72] = "";
#define  MATCH_CAL_MS    300000UL // 5 minutes
#define  MATCH_MIN_SPAN  40.0f    // pre must vary by at least this much to fit
#define  MATCH_STEADY_FRAC 0.03f  // reject samples changing faster than 3%/s
#define  MATCH_SLOPE_MIN 0.5f
#define  MATCH_SLOPE_MAX 2.0f
#define  MATCH_OFF_MAX   30.0f

// Corrected post reading. Never returns negative - subtracting the offset from
// an already-tiny reading would otherwise go below zero in very clean air.
inline float corrPost(float raw){ float v=(raw-pmMatchOffset)*pmMatchGain; return v>0?v:0; }
inline float postPm25() { return corrPost(dispPm2_25); }
inline float postAvg25(){ return corrPost(avgPost25.mean()); }
inline float postAvg1() { return corrPost(avgPost1.mean());  }
inline float postAvg10(){ return corrPost(avgPost10.mean()); }

// Must only be called when a new frame actually arrived. It used to run on
// every loop iteration, which re-applied the EMA thousands of times per second
// against the same stale sample — the value converged on the raw reading almost
// immediately, so the smoothing did nothing and the graphs came out jagged.
void smoothPms(bool newFrame1, bool newFrame2) {
  if (newFrame1 && pmsData1.valid) {
    float a = seenData1 ? PM_EMA_ALPHA : 1.0f;
    dispPm1_25 = dispPm1_25*(1-a) + pmsData1.pm25*a;
    dispPm1_1  = dispPm1_1 *(1-a) + pmsData1.pm1 *a;
    dispPm1_10 = dispPm1_10*(1-a) + pmsData1.pm10*a;
    accPre1 += pmsData1.pm1; accPre25 += pmsData1.pm25; accPre10 += pmsData1.pm10;
    accPreN++;
    avgPre1.push(pmsData1.pm1); avgPre25.push(pmsData1.pm25); avgPre10.push(pmsData1.pm10);
    seenData1 = true;
  }
  if (newFrame2 && pmsData2.valid) {
    float a = seenData2 ? PM_EMA_ALPHA : 1.0f;
    dispPm2_25 = dispPm2_25*(1-a) + pmsData2.pm25*a;
    dispPm2_1  = dispPm2_1 *(1-a) + pmsData2.pm1 *a;
    dispPm2_10 = dispPm2_10*(1-a) + pmsData2.pm10*a;
    accPost1 += pmsData2.pm1; accPost25 += pmsData2.pm25; accPost10 += pmsData2.pm10;
    accPostN++;
    avgPost1.push(pmsData2.pm1); avgPost25.push(pmsData2.pm25); avgPost10.push(pmsData2.pm10);
    seenData2 = true;
  }
}

// ============================================================
// BME680
// ============================================================
#ifndef FAKE_DATA
Adafruit_BME680 bme;
#endif

float    bmeTemp     = 0;
float    bmeHum      = 0;
float    bmePressure = 1013.25f;
float    bmeGasRes   = 85000;
uint32_t lastBmeSample = 0;
bool     bmeOk         = false;   // false = sensor missing / not responding
uint32_t lastBmeRetry  = 0;       // periodic re-init attempt

// ============================================================
// VOC SYSTEM
// ============================================================
#define GAS_FAST_ALPHA       0.154f
#define GAS_SLOW_ALPHA       0.0000165f
#define VOC_FREEZE_PCT       0.08f
#define VOC_RECORD_SUSTAIN_S 60
#define VOC_CALIB_HOURS      2.0f   // 2h of stable unfrozen air is enough for a working baseline
#define VOC_DRIFT_SLOTS      12

float    gasFast = 0, gasSlow = 0, gasRecord = 0, gasAq = 0;
bool     vocFrozen = false, vocCalibrated = false;
bool     vocSlowChecked = false;   // baseline plausibility test runs once
float    vocAccumHours = 0;
float    vocDriftBuf[VOC_DRIFT_SLOTS];
uint8_t  vocDriftIdx = 0;
bool     vocDriftFull = false;
uint32_t lastDriftSample = 0;
float    vocRecordCandidate = 0;
uint32_t vocRecordCandidateMs = 0;
uint32_t vocFrozenSinceMs = 0; // when freeze started, for duration estimate

// ============================================================
// SENSOR WARMUP
// ============================================================
#define WARMUP_MS 30000UL
bool     sensorWarmup  = false;
uint32_t warmupStartMs = 0;

void startWarmup() {
  sensorWarmup  = true;
  warmupStartMs = millis();
  Serial.println("Sensor warmup started — 30s pause");
}

bool isWarming() {
  if (!sensorWarmup) return false;
  if (millis() - warmupStartMs >= WARMUP_MS) {
    sensorWarmup = false;
    Serial.println("Sensor warmup complete");
    return false;
  }
  return true;
}

uint32_t warmupSecondsLeft() {
  if (!sensorWarmup) return 0;
  uint32_t elapsed = millis() - warmupStartMs;
  return elapsed >= WARMUP_MS ? 0 : (WARMUP_MS - elapsed) / 1000 + 1;
}

void loadVocState() {
  Preferences p; p.begin("airfilter", true);
  gasSlow       = p.getFloat("gasSlow",   0);
  gasRecord     = p.getFloat("gasRecord", 0);
  vocAccumHours = p.getFloat("vocHours",  0);
  p.end();
  vocCalibrated = (vocAccumHours >= VOC_CALIB_HOURS);
  Serial.printf("VOC slow:%.0f record:%.0f hrs:%.1f cal:%d\n",
    gasSlow, gasRecord, vocAccumHours, vocCalibrated);
}

void saveVocState() {
  Preferences p; p.begin("airfilter", false);
  p.putFloat("gasSlow",   gasSlow);
  p.putFloat("gasRecord", gasRecord);
  p.putFloat("vocHours",  vocAccumHours);
  p.end();
}

void updateVoc(float gas) {
  uint32_t now = millis();

  // A baseline restored from flash can be far from reality - saved before the
  // heater settled, or from a different environment. Because gasSlow is a
  // 7-day EMA it would take days to crawl back, and meanwhile the score
  // (fast/slow) pins at 100% and the device looks dead to VOCs. Check it once,
  // after the heater has had a couple of minutes, and start over if it is junk.
  if (!vocSlowChecked && now > 120000UL) {
    vocSlowChecked = true;
    if (gasSlow > 0 && (gasSlow > gas*3.0f || gasSlow < gas/3.0f)) {
      Serial.printf("VOC baseline %.0f implausible vs live %.0f - restarting it\n", gasSlow, gas);
      gasSlow = gas; vocAccumHours = 0; vocCalibrated = false;
    }
  }

  if (gasFast == 0) gasFast = gas;
  else gasFast = gasFast*(1-GAS_FAST_ALPHA) + gas*GAS_FAST_ALPHA;
  if (now - lastDriftSample >= 300000UL) {
    lastDriftSample = now;
    vocDriftBuf[vocDriftIdx] = gasFast;
    vocDriftIdx = (vocDriftIdx+1) % VOC_DRIFT_SLOTS;
    if (!vocDriftFull && vocDriftIdx == 0) vocDriftFull = true;
  }
  bool wasFrozen = vocFrozen;
  if (vocDriftFull || vocDriftIdx > 0) {
    int   oi     = vocDriftFull ? vocDriftIdx : 0;
    float oldest = vocDriftBuf[oi];
    if (oldest > 0) vocFrozen = (fabsf(gasFast - oldest) / oldest) > VOC_FREEZE_PCT;
  }
  if (!wasFrozen && vocFrozen) vocFrozenSinceMs = now;
  if (wasFrozen && !vocFrozen) vocFrozenSinceMs = 0;

  if (!vocFrozen) {
    if (gasSlow == 0) gasSlow = gas;
    else gasSlow = gasSlow*(1-GAS_SLOW_ALPHA) + gas*GAS_SLOW_ALPHA;
    vocAccumHours += 5.0f / 3600.0f;
    if (!vocCalibrated && vocAccumHours >= VOC_CALIB_HOURS) {
      vocCalibrated = true; Serial.println("VOC calibrated");
    }
  }
  if (!vocFrozen) {
    if (gas > vocRecordCandidate) { vocRecordCandidate = gas; vocRecordCandidateMs = now; }
    if (vocRecordCandidate > gasRecord &&
        (now - vocRecordCandidateMs) >= (VOC_RECORD_SUSTAIN_S * 1000UL)) {
      gasRecord = vocRecordCandidate;
      Serial.printf("New room record: %.0f\n", gasRecord);
    }
  } else {
    vocRecordCandidate = gas; vocRecordCandidateMs = now;
  }
  gasAq = gasSlow > 0 ? constrain((gasFast/gasSlow)*100, 0, 100) : 0;
}

// ============================================================
// SPIKE DETECTION
// ============================================================
#define SPIKE_WINDOW    60
#define SPIKE_THRESHOLD 50.0f
#define SPIKE_CLEAR_MS  30000

float    spikeRingBuf[SPIKE_WINDOW];
uint8_t  spikeRingIdx = 0, spikeRingFill = 0;
bool     spikeActive  = false;
uint32_t spikeClearMs = 0, lastSpikeSample = 0;

float getSpikeAvg() {
  if (!spikeRingFill) return 0;
  float s = 0;
  for (int i = 0; i < spikeRingFill; i++) s += spikeRingBuf[i];
  return s / spikeRingFill;
}

void updateSpike(float pm25) {
  uint32_t now = millis();
  if (now - lastSpikeSample < 1000) return;
  lastSpikeSample = now;
  spikeRingBuf[spikeRingIdx] = pm25;
  spikeRingIdx = (spikeRingIdx+1) % SPIKE_WINDOW;
  if (spikeRingFill < SPIKE_WINDOW) spikeRingFill++;
  if (spikeRingFill < 10) return;
  float avg = getSpikeAvg();
  if (!spikeActive && pm25 > avg + SPIKE_THRESHOLD) { spikeActive = true; spikeClearMs = 0; }
  if (spikeActive && pm25 < avg + SPIKE_THRESHOLD*0.5f) {
    if (!spikeClearMs) spikeClearMs = now;
    if (now - spikeClearMs > SPIKE_CLEAR_MS) { spikeActive = false; spikeClearMs = 0; }
  } else if (spikeActive) spikeClearMs = 0;
}

// ============================================================
// FAN
// 0 = silent  (gentle ramp, lower ceiling)
// 1 = normal  (default behaviour)
// 2 = scrub   (aggressive, fast ramp)
// PM source: 0=pm1, 1=pm25, 2=pm10, 3=auto(chase fastest)
// ============================================================
volatile uint32_t tachPulses = 0;
uint32_t lastTachMs = 0;
int      fanRpm = 0, fanDuty = FAN_MIN_DUTY;
bool     fanAutoMode  = true;
int      fanPerfMode  = 1; // 0=silent, 1=normal, 2=scrub
int      fanPmSrc     = 1; // 0=pm1, 1=pm25, 2=pm10, 3=auto

// Auto-tracking state — which PM is climbing fastest
int      fanAutoTracked = 1; // which PM is currently being chased (0/1/2)
float    fanAutoTrackDelta = 0; // rate of change of currently tracked value
float    _prevPm1 = 0, _prevPm25 = 0, _prevPm10 = 0;

void IRAM_ATTR tachISR() {
  static uint32_t lp = 0; uint32_t now = micros();
  if (now - lp > 1000) { tachPulses++; lp = now; }
}

void setFanDuty(int d) { fanDuty = constrain(d, FAN_MIN_DUTY, FAN_MAX_DUTY); ledcWrite(FAN_PWM, fanDuty); }

void autoFanControl(float pm1, float pm25, float pm10, bool spike) {
  // Resolve which PM reading to use
  float val = pm25; // default
  if (fanPmSrc == 0) {
    val = pm1;
  } else if (fanPmSrc == 2) {
    val = pm10;
  } else if (fanPmSrc == 3) {
    // Auto: pick fastest climbing
    float d1  = pm1  - _prevPm1;
    float d25 = pm25 - _prevPm25;
    float d10 = pm10 - _prevPm10;
    if (d25 >= d1 && d25 >= d10) { fanAutoTracked = 1; val = pm25; fanAutoTrackDelta = d25; }
    else if (d1 >= d25 && d1 >= d10) { fanAutoTracked = 0; val = pm1; fanAutoTrackDelta = d1; }
    else { fanAutoTracked = 2; val = pm10; fanAutoTrackDelta = d10; }
  }
  _prevPm1 = pm1; _prevPm25 = pm25; _prevPm10 = pm10;

  int   t;
  float s;
  if (fanPerfMode == 0) {
    t = spike?204:val>100?204:val>60?165:val>40?128:val>20?100:val>10?70:val>5?50:FAN_MIN_DUTY;
    s = spike ? 0.25f : 0.08f;
  } else if (fanPerfMode == 2) {
    t = spike?255:val>35?255:val>20?230:val>10?200:val>5?165:val>2?128:val>1?90:FAN_MIN_DUTY;
    s = spike ? 0.7f : 0.3f;
  } else {
    t = spike?255:val>80?255:val>50?204:val>35?165:val>20?128:val>10?90:val>5?60:FAN_MIN_DUTY;
    s = spike ? 0.5f : 0.15f;
  }
  fanDuty = (int)(fanDuty*(1-s) + t*s);
  ledcWrite(FAN_PWM, fanDuty);
}

void updateTach() {
  if (millis() - lastTachMs < 1000) return;
  noInterrupts(); uint32_t p = tachPulses; tachPulses = 0; interrupts();
  fanRpm = min((int)((p*60)/2), 3000); lastTachMs = millis();
}

// ============================================================
// RUNTIME
// ============================================================
float    totalRuntimeHrs = 0, filterRuntimeHrs = 0;
uint32_t sessionStartMs  = 0, lastRuntimeSave   = 0;

// ── Wall clock ────────────────────────────────────────────────
// time(nullptr) sits near zero until NTP lands, and in AP/travel mode it never
// syncs at all. History used to be stamped with millis()/1000 (uptime), which
// restarts at every boot, so saved points interleaved with new ones and the
// graph x-axis came out scrambled. We persist the last known good epoch and
// count forward from it, so timestamps stay real and monotonic even offline.
#define EPOCH_SANE 1700000000UL   // 2023-11-14; anything below is not a real clock
uint32_t epochBase = 0;           // best estimate of the epoch at boot

bool timeSynced() { return (uint32_t)time(nullptr) > EPOCH_SANE; }

// Returns a real epoch, or 0 if this device has never once known the time.
uint32_t nowEpoch() {
  uint32_t t = (uint32_t)time(nullptr);
  if (t > EPOCH_SANE) return t;
  if (epochBase > EPOCH_SANE) return epochBase + millis()/1000;
  return 0;
}

void loadRuntime() {
  Preferences p; p.begin("airfilter", true);
  totalRuntimeHrs  = p.getFloat("totalHrs",  0);
  filterRuntimeHrs = p.getFloat("filterHrs", 0);
  pmMatchGain      = p.getFloat("pmGain",    1.0f);
  pmMatchOffset    = p.getFloat("pmOff",     0.0f);
  epochBase        = p.getULong("epoch", 0);   // clock carried over from last run
  pmSwap           = p.getBool("pmSwap", false);
  p.end(); sessionStartMs = millis();
}
void saveRuntime() {
  float s = (millis()-sessionStartMs) / 3600000.0f;
  Preferences p; p.begin("airfilter", false);
  p.putFloat("totalHrs",  totalRuntimeHrs  + s);
  p.putFloat("filterHrs", filterRuntimeHrs + s);
  p.putFloat("pmGain",    pmMatchGain);
  p.putFloat("pmOff",     pmMatchOffset);
  uint32_t e = nowEpoch();
  if (e > EPOCH_SANE) p.putULong("epoch", e); // so the clock survives a reboot
  p.end();
}
float getTotalHrs()  { return totalRuntimeHrs  + (millis()-sessionStartMs)/3600000.0f; }
float getFilterHrs() { return filterRuntimeHrs + (millis()-sessionStartMs)/3600000.0f; }

// ============================================================
// GRAPH HISTORY
// ============================================================
#define PM_HIST_MAX  360
#define BME_HIST_MAX 576

static float    h_pre1[PM_HIST_MAX],  h_pre25[PM_HIST_MAX],  h_pre10[PM_HIST_MAX];
static float    h_post1[PM_HIST_MAX], h_post25[PM_HIST_MAX], h_post10[PM_HIST_MAX];
static uint32_t h_pm_ts[PM_HIST_MAX];
static int      h_pm_idx = 0, h_pm_count = 0;
uint32_t        lastPmHistory = 0;

static float    h_temp[BME_HIST_MAX], h_hum[BME_HIST_MAX], h_press[BME_HIST_MAX];
static float    h_gasFast[BME_HIST_MAX], h_gasSlow[BME_HIST_MAX];
static uint8_t  h_frozen[BME_HIST_MAX];
static uint32_t h_bme_ts[BME_HIST_MAX];
static int      h_bme_idx = 0, h_bme_count = 0;
uint32_t        lastBmeHistory = 0;

void pushPmHistory() {
  uint32_t now = millis(); if (now-lastPmHistory<30000) return;
  uint32_t ts = nowEpoch(); if (!ts) return;   // no clock yet — don't log junk times
  lastPmHistory=now;
  // Mean over the window; fall back to the live value if a sensor went quiet
  // so a stalled sensor doesn't punch a zero into the graph.
  h_pre1[h_pm_idx]  = accPreN  ? (float)(accPre1 /accPreN)  : dispPm1_1;
  h_pre25[h_pm_idx] = accPreN  ? (float)(accPre25/accPreN)  : dispPm1_25;
  h_pre10[h_pm_idx] = accPreN  ? (float)(accPre10/accPreN)  : dispPm1_10;
  h_post1[h_pm_idx] = accPostN ? (float)(accPost1 /accPostN): dispPm2_1;
  h_post25[h_pm_idx]= accPostN ? (float)(accPost25/accPostN): dispPm2_25;
  h_post10[h_pm_idx]= accPostN ? (float)(accPost10/accPostN): dispPm2_10;
  accPre1=accPre25=accPre10=0; accPreN=0;
  accPost1=accPost25=accPost10=0; accPostN=0;
  h_pm_ts[h_pm_idx]=ts;
  h_pm_idx=(h_pm_idx+1)%PM_HIST_MAX; if(h_pm_count<PM_HIST_MAX) h_pm_count++;
}

void pushBmeHistory() {
  uint32_t now = millis(); if (now-lastBmeHistory<300000) return;
  uint32_t ts = nowEpoch(); if (!ts) return;   // no clock yet — don't log junk times
  lastBmeHistory=now;
  h_temp[h_bme_idx]=(bmeTemp*9/5)+32; h_hum[h_bme_idx]=bmeHum; h_press[h_bme_idx]=bmePressure;
  h_gasFast[h_bme_idx]=gasFast/1000.0f; h_gasSlow[h_bme_idx]=gasSlow/1000.0f;
  h_frozen[h_bme_idx]=vocFrozen?1:0; h_bme_ts[h_bme_idx]=ts;
  h_bme_idx=(h_bme_idx+1)%BME_HIST_MAX; if(h_bme_count<BME_HIST_MAX) h_bme_count++;
}

void saveHistory() {
  File f=LittleFS.open("/hist_pm.bin","w");
  if(f){f.write((uint8_t*)&h_pm_idx,sizeof(h_pm_idx));f.write((uint8_t*)&h_pm_count,sizeof(h_pm_count));
    f.write((uint8_t*)h_pm_ts,sizeof(h_pm_ts));f.write((uint8_t*)h_pre1,sizeof(h_pre1));
    f.write((uint8_t*)h_pre25,sizeof(h_pre25));f.write((uint8_t*)h_pre10,sizeof(h_pre10));
    f.write((uint8_t*)h_post1,sizeof(h_post1));f.write((uint8_t*)h_post25,sizeof(h_post25));
    f.write((uint8_t*)h_post10,sizeof(h_post10));f.close();}
  File g=LittleFS.open("/hist_bme.bin","w");
  if(g){g.write((uint8_t*)&h_bme_idx,sizeof(h_bme_idx));g.write((uint8_t*)&h_bme_count,sizeof(h_bme_count));
    g.write((uint8_t*)h_bme_ts,sizeof(h_bme_ts));g.write((uint8_t*)h_temp,sizeof(h_temp));
    g.write((uint8_t*)h_hum,sizeof(h_hum));g.write((uint8_t*)h_press,sizeof(h_press));
    g.write((uint8_t*)h_gasFast,sizeof(h_gasFast));g.write((uint8_t*)h_gasSlow,sizeof(h_gasSlow));
    g.write((uint8_t*)h_frozen,sizeof(h_frozen));g.close();}
}

void loadHistory() {
  File f=LittleFS.open("/hist_pm.bin","r");
  if(f&&f.size()>0){f.read((uint8_t*)&h_pm_idx,sizeof(h_pm_idx));f.read((uint8_t*)&h_pm_count,sizeof(h_pm_count));
    f.read((uint8_t*)h_pm_ts,sizeof(h_pm_ts));f.read((uint8_t*)h_pre1,sizeof(h_pre1));
    f.read((uint8_t*)h_pre25,sizeof(h_pre25));f.read((uint8_t*)h_pre10,sizeof(h_pre10));
    f.read((uint8_t*)h_post1,sizeof(h_post1));f.read((uint8_t*)h_post25,sizeof(h_post25));
    f.read((uint8_t*)h_post10,sizeof(h_post10));f.close();
    // Older firmware stamped these with uptime, not a real clock. Such points
    // sort wrongly against real ones, so drop them rather than draw a mess.
    if(h_pm_count>0){
      int newest=(h_pm_idx-1+PM_HIST_MAX)%PM_HIST_MAX;
      if(h_pm_ts[newest]<EPOCH_SANE){
        h_pm_idx=0; h_pm_count=0; memset(h_pm_ts,0,sizeof(h_pm_ts));
        Serial.println("PM history had no real timestamps — discarded");
      }
    }
    Serial.printf("PM history: %d pts\n",h_pm_count);}
  File g=LittleFS.open("/hist_bme.bin","r");
  if(g&&g.size()>0){g.read((uint8_t*)&h_bme_idx,sizeof(h_bme_idx));g.read((uint8_t*)&h_bme_count,sizeof(h_bme_count));
    g.read((uint8_t*)h_bme_ts,sizeof(h_bme_ts));g.read((uint8_t*)h_temp,sizeof(h_temp));
    g.read((uint8_t*)h_hum,sizeof(h_hum));g.read((uint8_t*)h_press,sizeof(h_press));
    g.read((uint8_t*)h_gasFast,sizeof(h_gasFast));g.read((uint8_t*)h_gasSlow,sizeof(h_gasSlow));
    g.read((uint8_t*)h_frozen,sizeof(h_frozen));g.close();
    if(h_bme_count>0){
      int newest=(h_bme_idx-1+BME_HIST_MAX)%BME_HIST_MAX;
      if(h_bme_ts[newest]<EPOCH_SANE){
        h_bme_idx=0; h_bme_count=0; memset(h_bme_ts,0,sizeof(h_bme_ts));
        Serial.println("BME history had no real timestamps — discarded");
      }
    }
    Serial.printf("BME history: %d pts\n",h_bme_count);}
}

// ============================================================
// EFFICIENCY HISTORY
// ============================================================
#define EFF_TODAY_MAX 288
#define EFF_WEEK_MAX  7

static float    h_eff_today[EFF_TODAY_MAX];
static uint32_t h_eff_today_ts[EFF_TODAY_MAX];
static int      h_eff_today_idx=0, h_eff_today_count=0;
static float    h_eff_week[EFF_WEEK_MAX];
static uint32_t h_eff_week_ts[EFF_WEEK_MAX];
static int      h_eff_week_count=0;
// "Today" holds one point per 5 minutes: the mean of the 30 s readings in
// that slot, so 288 points really cover 24 hours. (It used to store every
// 30 s reading, which only reached back 2.4 hours.)
#define EFF_SLOT_MS 300000UL
static double   effDaySum=0;   // running total for the daily average
static uint32_t effDayN=0;
static int      effDayOfYear=-1;
static double   effSlotSum=0;
static uint16_t effSlotN=0;
uint32_t        lastEffHistory=0, effSlotStartMs=0;

void pushEffHistory(float eff) {
  uint32_t now=millis(); if(now-lastEffHistory<30000) return;
  uint32_t ts=nowEpoch(); if(!ts) return;      // no clock yet — don't log junk times
  lastEffHistory=now;
  if(effSlotN==0) effSlotStartMs=now;
  effSlotSum+=eff; effSlotN++;
  if(now-effSlotStartMs>=EFF_SLOT_MS-15000){
    h_eff_today[h_eff_today_idx]=(float)(effSlotSum/effSlotN); h_eff_today_ts[h_eff_today_idx]=ts;
    h_eff_today_idx=(h_eff_today_idx+1)%EFF_TODAY_MAX;
    if(h_eff_today_count<EFF_TODAY_MAX) h_eff_today_count++;
    effSlotSum=0; effSlotN=0;
  }
  struct tm ti;
  if(getLocalTime(&ti,100)){
    int doy=ti.tm_yday; if(effDayOfYear==-1) effDayOfYear=doy;
    if(doy!=effDayOfYear&&effDayN>0){
      float avg=(float)(effDaySum/effDayN);
      if(h_eff_week_count>=EFF_WEEK_MAX){
        for(int i=0;i<EFF_WEEK_MAX-1;i++){h_eff_week[i]=h_eff_week[i+1];h_eff_week_ts[i]=h_eff_week_ts[i+1];}
        h_eff_week[EFF_WEEK_MAX-1]=avg; h_eff_week_ts[EFF_WEEK_MAX-1]=ts;
      } else { h_eff_week[h_eff_week_count]=avg; h_eff_week_ts[h_eff_week_count]=ts; h_eff_week_count++; }
      effDaySum=0; effDayN=0; effDayOfYear=doy;
    }
    effDaySum+=eff; effDayN++;
  }
}

void saveEffHistory() {
  File f=LittleFS.open("/hist_eff_today.bin","w");
  if(f){f.write((uint8_t*)&h_eff_today_idx,sizeof(h_eff_today_idx));f.write((uint8_t*)&h_eff_today_count,sizeof(h_eff_today_count));
    f.write((uint8_t*)h_eff_today_ts,sizeof(h_eff_today_ts));f.write((uint8_t*)h_eff_today,sizeof(h_eff_today));f.close();}
  File g=LittleFS.open("/hist_eff_week.bin","w");
  if(g){g.write((uint8_t*)&h_eff_week_count,sizeof(h_eff_week_count));g.write((uint8_t*)h_eff_week_ts,sizeof(h_eff_week_ts));
    g.write((uint8_t*)h_eff_week,sizeof(h_eff_week));g.close();}
}

void loadEffHistory() {
  File f=LittleFS.open("/hist_eff_today.bin","r");
  if(f&&f.size()>0){f.read((uint8_t*)&h_eff_today_idx,sizeof(h_eff_today_idx));f.read((uint8_t*)&h_eff_today_count,sizeof(h_eff_today_count));
    f.read((uint8_t*)h_eff_today_ts,sizeof(h_eff_today_ts));f.read((uint8_t*)h_eff_today,sizeof(h_eff_today));f.close();}
  File g=LittleFS.open("/hist_eff_week.bin","r");
  if(g&&g.size()>0){g.read((uint8_t*)&h_eff_week_count,sizeof(h_eff_week_count));g.read((uint8_t*)h_eff_week_ts,sizeof(h_eff_week_ts));
    g.read((uint8_t*)h_eff_week,sizeof(h_eff_week));g.close();}
}

// ============================================================
// JSON HELPERS
// ============================================================
String ringF(float* b, int idx, int count, int maxLen) {
  String o = "["; int s = count<maxLen?0:idx;
  for (int i=0;i<count;i++){int p=(s+i)%maxLen;if(i>0)o+=',';o+=String(b[p],1);}
  return o+"]";
}
String ringU8(uint8_t* b, int idx, int count, int maxLen) {
  String o = "["; int s = count<maxLen?0:idx;
  for (int i=0;i<count;i++){int p=(s+i)%maxLen;if(i>0)o+=',';o+=String(b[p]);}
  return o+"]";
}
String ringTs(uint32_t* b, int idx, int count, int maxLen) {
  String o = "["; int s = count<maxLen?0:idx;
  for (int i=0;i<count;i++){int p=(s+i)%maxLen;if(i>0)o+=',';o+=String(b[p]);}
  return o+"]";
}

// ============================================================
// WEB SERVER
// ============================================================
WebServer server(80);

// File storage (LittleFS) status, shown when the dashboard is missing.
bool     fsOk = false;
uint32_t flashPhysical = 0;   // real chip size; ESP.getFlashChipSize() is what the IDE was told
String storageInfo() {
  String s = "Storage: ";
  if (fsOk) s += String(LittleFS.usedBytes()/1024) + " KB used of " + String(LittleFS.totalBytes()/1024) + " KB";
  else      s += "NOT mounted - files can't be saved";
  s += ". Flash chip: " + String(flashPhysical/1048576) + " MB, firmware built for " + String(ESP.getFlashChipSize()/1048576) + " MB.";
  if (flashPhysical && flashPhysical < ESP.getFlashChipSize())
    s += " <b>The chip is smaller than the IDE setting: set Tools &rarr; Flash Size to " + String(flashPhysical/1048576) +
         "MB and Partition Scheme to \"Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)\", then flash over USB.</b>";
  return s;
}

bool isApMode() { return WiFi.getMode()==WIFI_AP || WiFi.getMode()==WIFI_AP_STA; }

// ============================================================
// NETWORK NAME  (/hostname?h=VlottizAirpure, empty h = back to default)
// ============================================================
uint32_t restartAtMs = 0;   // non-zero: reboot once millis() passes it

void handleHostname() {
  if (!server.hasArg("h")) { server.send(400,"application/json","{\"error\":\"missing h\"}"); return; }
  String raw = server.arg("h");
  String h = sanitizeHost(raw);
  raw.trim();
  if (raw.length() && !h.length()) {
    server.send(400,"application/json","{\"error\":\"use letters, digits and dashes, with at least one letter\"}"); return;
  }
  h.toCharArray(customHost, sizeof(customHost));
  Preferences p; p.begin("airfilter",false); p.putString("host",h); p.end();
  applyHostName();
  Serial.printf("Network name -> %s (restarting)\n", mdnsName);
  String resp="{\"ok\":true,\"host\":\""; resp+=mdnsName; resp+="\",\"restart\":true}";
  server.send(200,"application/json",resp);
  // Restart so the router learns the new DHCP hostname on the next lease.
  restartAtMs = millis() + 1500;
}

// ============================================================
// GITHUB OTA
// Release files (made by .github/workflows/build.yml on a v* tag):
//   version.txt       the tag, e.g. v7.1.0
//   airfilter.ino.bin firmware
//   index.html.gz     matching dashboard, gzipped
// ============================================================
// Root CAs for github.com and its download host. ESP32 checks the server
// certificate chain against these, so a spoofed server can't push firmware.
static const char GH_ROOT_CAS[] = R"PEM(
-----BEGIN CERTIFICATE-----
MIICjzCCAhWgAwIBAgIQXIuZxVqUxdJxVt7NiYDMJjAKBggqhkjOPQQDAzCBiDEL
MAkGA1UEBhMCVVMxEzARBgNVBAgTCk5ldyBKZXJzZXkxFDASBgNVBAcTC0plcnNl
eSBDaXR5MR4wHAYDVQQKExVUaGUgVVNFUlRSVVNUIE5ldHdvcmsxLjAsBgNVBAMT
JVVTRVJUcnVzdCBFQ0MgQ2VydGlmaWNhdGlvbiBBdXRob3JpdHkwHhcNMTAwMjAx
MDAwMDAwWhcNMzgwMTE4MjM1OTU5WjCBiDELMAkGA1UEBhMCVVMxEzARBgNVBAgT
Ck5ldyBKZXJzZXkxFDASBgNVBAcTC0plcnNleSBDaXR5MR4wHAYDVQQKExVUaGUg
VVNFUlRSVVNUIE5ldHdvcmsxLjAsBgNVBAMTJVVTRVJUcnVzdCBFQ0MgQ2VydGlm
aWNhdGlvbiBBdXRob3JpdHkwdjAQBgcqhkjOPQIBBgUrgQQAIgNiAAQarFRaqflo
I+d61SRvU8Za2EurxtW20eZzca7dnNYMYf3boIkDuAUU7FfO7l0/4iGzzvfUinng
o4N+LZfQYcTxmdwlkWOrfzCjtHDix6EznPO/LlxTsV+zfTJ/ijTjeXmjQjBAMB0G
A1UdDgQWBBQ64QmG1M8ZwpZ2dEl23OA1xmNjmjAOBgNVHQ8BAf8EBAMCAQYwDwYD
VR0TAQH/BAUwAwEB/zAKBggqhkjOPQQDAwNoADBlAjA2Z6EWCNzklwBBHU6+4WMB
zzuqQhFkoJ2UOQIReVx7Hfpkue4WQrO/isIJxOzksU0CMQDpKmFHjFJKS04YcPbW
RNZu9YO6bVi9JNlWSOrvxKJGgYhqOkbRqZtNyWHa0V1Xahg=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIF3jCCA8agAwIBAgIQAf1tMPyjylGoG7xkDjUDLTANBgkqhkiG9w0BAQwFADCB
iDELMAkGA1UEBhMCVVMxEzARBgNVBAgTCk5ldyBKZXJzZXkxFDASBgNVBAcTC0pl
cnNleSBDaXR5MR4wHAYDVQQKExVUaGUgVVNFUlRSVVNUIE5ldHdvcmsxLjAsBgNV
BAMTJVVTRVJUcnVzdCBSU0EgQ2VydGlmaWNhdGlvbiBBdXRob3JpdHkwHhcNMTAw
MjAxMDAwMDAwWhcNMzgwMTE4MjM1OTU5WjCBiDELMAkGA1UEBhMCVVMxEzARBgNV
BAgTCk5ldyBKZXJzZXkxFDASBgNVBAcTC0plcnNleSBDaXR5MR4wHAYDVQQKExVU
aGUgVVNFUlRSVVNUIE5ldHdvcmsxLjAsBgNVBAMTJVVTRVJUcnVzdCBSU0EgQ2Vy
dGlmaWNhdGlvbiBBdXRob3JpdHkwggIiMA0GCSqGSIb3DQEBAQUAA4ICDwAwggIK
AoICAQCAEmUXNg7D2wiz0KxXDXbtzSfTTK1Qg2HiqiBNCS1kCdzOiZ/MPans9s/B
3PHTsdZ7NygRK0faOca8Ohm0X6a9fZ2jY0K2dvKpOyuR+OJv0OwWIJAJPuLodMkY
tJHUYmTbf6MG8YgYapAiPLz+E/CHFHv25B+O1ORRxhFnRghRy4YUVD+8M/5+bJz/
Fp0YvVGONaanZshyZ9shZrHUm3gDwFA66Mzw3LyeTP6vBZY1H1dat//O+T23LLb2
VN3I5xI6Ta5MirdcmrS3ID3KfyI0rn47aGYBROcBTkZTmzNg95S+UzeQc0PzMsNT
79uq/nROacdrjGCT3sTHDN/hMq7MkztReJVni+49Vv4M0GkPGw/zJSZrM233bkf6
c0Plfg6lZrEpfDKEY1WJxA3Bk1QwGROs0303p+tdOmw1XNtB1xLaqUkL39iAigmT
Yo61Zs8liM2EuLE/pDkP2QKe6xJMlXzzawWpXhaDzLhn4ugTncxbgtNMs+1b/97l
c6wjOy0AvzVVdAlJ2ElYGn+SNuZRkg7zJn0cTRe8yexDJtC/QV9AqURE9JnnV4ee
UB9XVKg+/XRjL7FQZQnmWEIuQxpMtPAlR1n6BB6T1CZGSlCBst6+eLf8ZxXhyVeE
Hg9j1uliutZfVS7qXMYoCAQlObgOK6nyTJccBz8NUvXt7y+CDwIDAQABo0IwQDAd
BgNVHQ4EFgQUU3m/WqorSs9UgOHYm8Cd8rIDZsswDgYDVR0PAQH/BAQDAgEGMA8G
A1UdEwEB/wQFMAMBAf8wDQYJKoZIhvcNAQEMBQADggIBAFzUfA3P9wF9QZllDHPF
Up/L+M+ZBn8b2kMVn54CVVeWFPFSPCeHlCjtHzoBN6J2/FNQwISbxmtOuowhT6KO
VWKR82kV2LyI48SqC/3vqOlLVSoGIG1VeCkZ7l8wXEskEVX/JJpuXior7gtNn3/3
ATiUFJVDBwn7YKnuHKsSjKCaXqeYalltiz8I+8jRRa8YFWSQEg9zKC7F4iRO/Fjs
8PRF/iKz6y+O0tlFYQXBl2+odnKPi4w2r78NBc5xjeambx9spnFixdjQg3IM8WcR
iQycE0xyNN+81XHfqnHd4blsjDwSXWXavVcStkNr/+XeTWYRUc+ZruwXtuhxkYze
Sf7dNXGiFSeUHM9h4ya7b6NnJSFd5t0dCy5oGzuCr+yDZ4XUmFF0sbmZgIn/f3gZ
XHlKYC6SQK5MNyosycdiyA5d9zZbyuAlJQG03RoHnHcAP9Dc1ew91Pq7P8yF1m9/
qS3fuQL39ZeatTXaw2ewh0qpKJ4jjv9cJ2vhsE/zB+4ALtRZh8tSQZXq9EfX7mRB
VXyNWQKV3WKdwrnuWih0hKWbt5DHDAff9Yk2dDLWKMGwsAvgnEzDHNb842m1R0aB
L6KCq9NjRHDEjf8tM7qtj3u1cIiuPhnPQCjY/MiQu12ZIvVS5ljFH4gxQ+6IHdfG
jjxDah2nGN59PRbxYvnKkKj9
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIICOjCCAcGgAwIBAgIQQvLM2htpN0RfFf51KBC49DAKBggqhkjOPQQDAzBfMQsw
CQYDVQQGEwJHQjEYMBYGA1UEChMPU2VjdGlnbyBMaW1pdGVkMTYwNAYDVQQDEy1T
ZWN0aWdvIFB1YmxpYyBTZXJ2ZXIgQXV0aGVudGljYXRpb24gUm9vdCBFNDYwHhcN
MjEwMzIyMDAwMDAwWhcNNDYwMzIxMjM1OTU5WjBfMQswCQYDVQQGEwJHQjEYMBYG
A1UEChMPU2VjdGlnbyBMaW1pdGVkMTYwNAYDVQQDEy1TZWN0aWdvIFB1YmxpYyBT
ZXJ2ZXIgQXV0aGVudGljYXRpb24gUm9vdCBFNDYwdjAQBgcqhkjOPQIBBgUrgQQA
IgNiAAR2+pmpbiDt+dd34wc7qNs9Xzjoq1WmVk/WSOrsfy2qw7LFeeyZYX8QeccC
WvkEN/U0NSt3zn8gj1KjAIns1aeibVvjS5KToID1AZTc8GgHHs3u/iVStSBDHBv+
6xnOQ6OjQjBAMB0GA1UdDgQWBBTRItpMWfFLXyY4qp3W7usNw/upYTAOBgNVHQ8B
Af8EBAMCAYYwDwYDVR0TAQH/BAUwAwEB/zAKBggqhkjOPQQDAwNnADBkAjAn7qRa
qCG76UeXlImldCBteU/IvZNeWBj7LRoAasm4PdCkT0RHlAFWovgzJQxC36oCMB3q
4S6ILuH5px0CMk7yn2xVdOOurvulGu7t0vzCAxHrRVxgED1cf5kDW21USAGKcw==
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIFijCCA3KgAwIBAgIQdY39i658BwD6qSWn4cetFDANBgkqhkiG9w0BAQwFADBf
MQswCQYDVQQGEwJHQjEYMBYGA1UEChMPU2VjdGlnbyBMaW1pdGVkMTYwNAYDVQQD
Ey1TZWN0aWdvIFB1YmxpYyBTZXJ2ZXIgQXV0aGVudGljYXRpb24gUm9vdCBSNDYw
HhcNMjEwMzIyMDAwMDAwWhcNNDYwMzIxMjM1OTU5WjBfMQswCQYDVQQGEwJHQjEY
MBYGA1UEChMPU2VjdGlnbyBMaW1pdGVkMTYwNAYDVQQDEy1TZWN0aWdvIFB1Ymxp
YyBTZXJ2ZXIgQXV0aGVudGljYXRpb24gUm9vdCBSNDYwggIiMA0GCSqGSIb3DQEB
AQUAA4ICDwAwggIKAoICAQCTvtU2UnXYASOgHEdCSe5jtrch/cSV1UgrJnwUUxDa
ef0rty2k1Cz66jLdScK5vQ9IPXtamFSvnl0xdE8H/FAh3aTPaE8bEmNtJZlMKpnz
SDBh+oF8HqcIStw+KxwfGExxqjWMrfhu6DtK2eWUAtaJhBOqbchPM8xQljeSM9xf
iOefVNlI8JhD1mb9nxc4Q8UBUQvX4yMPFF1bFOdLvt30yNoDN9HWOaEhUTCDsG3X
ME6WW5HwcCSrv0WBZEMNvSE6Lzzpng3LILVCJ8zab5vuZDCQOc2TZYEhMbUjUDM3
IuM47fgxMMxF/mL50V0yeUKH32rMVhlATc6qu/m1dkmU8Sf4kaWD5QazYw6A3OAS
VYCmO2a0OYctyPDQ0RTp5A1NDvZdV3LFOxxHVp3i1fuBYYzMTYCQNFu31xR13NgE
SJ/AwSiItOkcyqex8Va3e0lMWeUgFaiEAin6OJRpmkkGj80feRQXEgyDet4fsZfu
+Zd4KKTIRJLpfSYFplhym3kT2BFfrsU4YjRosoYwjviQYZ4ybPUHNs2iTG7sijbt
8uaZFURww3y8nDnAtOFr94MlI1fZEoDlSfB1D++N6xybVCi0ITz8fAr/73trdf+L
HaAZBav6+CuBQug4urv7qv094PPK306Xlynt8xhW6aWWrL3DkJiy4Pmi1KZHQ3xt
zwIDAQABo0IwQDAdBgNVHQ4EFgQUVnNYZJX5khqwEioEYnmhQBWIIUkwDgYDVR0P
AQH/BAQDAgGGMA8GA1UdEwEB/wQFMAMBAf8wDQYJKoZIhvcNAQEMBQADggIBAC9c
mTz8Bl6MlC5w6tIyMY208FHVvArzZJ8HXtXBc2hkeqK5Duj5XYUtqDdFqij0lgVQ
YKlJfp/imTYpE0RHap1VIDzYm/EDMrraQKFz6oOht0SmDpkBm+S8f74TlH7Kph52
gDY9hAaLMyZlbcp+nv4fjFg4exqDsQ+8FxG75gbMY/qB8oFM2gsQa6H61SilzwZA
Fv97fRheORKkU55+MkIQpiGRqRxOF3yEvJ+M0ejf5lG5Nkc/kLnHvALcWxxPDkjB
JYOcCj+esQMzEhonrPcibCTRAUH4WAP+JWgiH5paPHxsnnVI84HxZmduTILA7rpX
DhjvLpr3Etiga+kFpaHpaPi8TD8SHkXoUsCjvxInebnMMTzD9joiFgOgyY9mpFui
TdaBJQbpdqQACj7LzTWb4OE4y2BThihCQRxEV+ioratF4yUQvNs+ZUH7G6aXD+u5
dHn5HrwdVw1Hr8Mvn4dGp+smWg9WY7ViYG4A++MnESLn/pmPNPW56MORcr3Ywx65
LvKRRFHQV80MNNVIIb/bE/FmJUNS0nAiNs2fxBx1IK1jcmMGDw4nztJqDby1ORrp
0XZ60Vzk50lJLVU3aPAaOpg+VBeHVOmmJ1CJeyAvP/+/oYtKR5j/K3tJPsMpRmAY
QqszKbrAKbkTidOIijlBO8n9pu0f9GBj39ItVQGL
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
)PEM";

String   ghLatest     = "";      // tag of the latest release, "" = unknown
String   ghStatus     = "Not checked yet";
bool     ghAuto       = false;   // install new releases automatically
bool     ghBusy       = false;
bool     ghCheckReq   = false, ghInstallReq = false, ghDashReq = false;
uint32_t ghLastCheckMs = 0;
bool     ghEverChecked = false;
#define  GH_FIRST_CHECK_MS  120000UL      // 2 min after boot
#define  GH_CHECK_EVERY_MS  86400000UL    // then daily

// Compares "v7.1.0" style versions. >0 when a is newer than b.
int verCmp(const String& a, const String& b) {
  int x[3]={0,0,0}, y[3]={0,0,0};
  sscanf(a.c_str()+(a.startsWith("v")||a.startsWith("V")?1:0), "%d.%d.%d", &x[0],&x[1],&x[2]);
  sscanf(b.c_str()+(b.startsWith("v")||b.startsWith("V")?1:0), "%d.%d.%d", &y[0],&y[1],&y[2]);
  for (int i=0;i<3;i++) if (x[i]!=y[i]) return x[i]>y[i]?1:-1;
  return 0;
}
bool ghUpdateAvailable() { return ghLatest.length() && verCmp(ghLatest, FW_VERSION) > 0; }

String ghUrl(const String& tag, const char* file) {
  String u = "https://github.com/"; u += OTA_GITHUB_REPO;
  if (tag.length()) { u += "/releases/download/"; u += tag; }
  else               u += "/releases/latest/download";
  u += "/"; u += file;
  return u;
}

// GET over HTTPS (follows GitHub's redirect to its download host).
// Returns the HTTP code; negative = connection/TLS error.
int ghFetch(const String& url, String* body, const char* toFile) {
  NetworkClientSecure client;
  client.setCACert(GH_ROOT_CAS);
  client.setTimeout(15);
  HTTPClient http;
  http.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);
  http.setUserAgent(String("AirPure/") + FW_VERSION);
  http.setTimeout(15000);
  if (!http.begin(client, url)) return -100;
  int code = http.GET();
  if (code == 200) {
    if (body) *body = http.getString();
    if (toFile) {
      File f = LittleFS.open(toFile, "w");
      int n = f ? http.writeToStream(&f) : -101;
      if (f) f.close();
      if (n <= 0) { LittleFS.remove(toFile); code = -102; }
      else Serial.printf("GitHub: saved %s (%d bytes)\n", toFile, n);
    }
  }
  http.end();
  return code;
}

String ghErr(int code) {
  if (code == 404) return "Not found on GitHub - no release yet, or the repo is private";
  if (code < 0)    return "Couldn't reach GitHub (" + String(code) + ")";
  return "GitHub answered HTTP " + String(code);
}

void ghCheck() {
  String body;
  int code = ghFetch(ghUrl("", "version.txt"), &body, nullptr);
  ghLastCheckMs = millis(); ghEverChecked = true;
  if (code != 200) {
    ghStatus = ghErr(code);
    Serial.printf("GitHub check: %s\n", ghStatus.c_str());
    ghLastCheckMs = millis() - GH_CHECK_EVERY_MS + 3600000UL;   // try again in an hour
    return;
  }
  body.trim();
  if (!body.length() || body.length() > 20) { ghStatus = "Bad version.txt in the release"; return; }
  ghLatest = body;
  ghStatus = ghUpdateAvailable() ? "Update available: " + ghLatest : "Up to date";
  Serial.printf("GitHub check: latest %s, running %s\n", ghLatest.c_str(), FW_VERSION);
}

// Downloads index.html for a tag and swaps it in. Used on its own to restore a
// missing dashboard, and as part of a firmware install.
void ghSwapDashboard() {
  LittleFS.remove("/index.html"); LittleFS.remove("/index.html.gz");
  LittleFS.rename("/index.new","/index.html.gz");
}
bool ghFetchDashboard(const String& tag, bool swapNow) {
  int code = ghFetch(ghUrl(tag, "index.html.gz"), nullptr, "/index.new");
  if (code != 200) { ghStatus = "Dashboard download failed: " + ghErr(code); return false; }
  if (swapNow) ghSwapDashboard();
  return true;
}

void ghInstall() {
  if (!ghLatest.length()) ghCheck();
  if (!ghUpdateAvailable()) { if (ghLatest.length()) ghStatus = "Already up to date"; return; }
  String tag = ghLatest;
  Serial.printf("GitHub: installing %s\n", tag.c_str());
  saveRuntime(); saveVocState(); saveHistory(); saveEffHistory();

  // Dashboard first, kept aside until the firmware is safely written.
  bool haveDash = ghFetchDashboard(tag, false);

  NetworkClientSecure client;
  client.setCACert(GH_ROOT_CAS);
  client.setTimeout(30);
  httpUpdate.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);
  httpUpdate.rebootOnUpdate(false);
  httpUpdate.onProgress([](int cur, int total){
    static int lastPct = -10;
    int pct = total > 0 ? (int)(100LL*cur/total) : 0;
    if (pct >= lastPct + 10 || pct == 100) { Serial.printf("GitHub OTA %d%%\n", pct); lastPct = pct; }
  });
  t_httpUpdate_return r = httpUpdate.update(client, ghUrl(tag, "airfilter.ino.bin"), FW_VERSION);
  if (r != HTTP_UPDATE_OK) {
    LittleFS.remove("/index.new");
    ghStatus = "Install failed: " + httpUpdate.getLastErrorString();
    Serial.println(ghStatus);
    return;
  }
  if (haveDash) ghSwapDashboard();
  Serial.println("GitHub OTA done - restarting");
  delay(500);
  ESP.restart();
}

// Runs from loop(). Downloads block the loop (the web server pauses), so the
// HTTP handlers only set a flag and answer at once.
void ghTick() {
  if (!wifiConnected || ghBusy) return;
  uint32_t now = millis();
  bool due = ghEverChecked ? (now - ghLastCheckMs >= GH_CHECK_EVERY_MS) : (now >= GH_FIRST_CHECK_MS);
  if (!(ghCheckReq || ghInstallReq || ghDashReq || due)) return;
  ghBusy = true;
  wdtDelete();   // a TLS download can take longer than the watchdog allows
  if (ghDashReq) {
    ghDashReq = false;
    // The dashboard built with this firmware's own release.
    if (ghFetchDashboard(FW_VERSION, true)) ghStatus = "Dashboard restored";
  }
  if (ghCheckReq || due) {
    ghCheckReq = false;
    ghCheck();
    if (ghAuto && ghUpdateAvailable()) ghInstallReq = true;
  }
  if (ghInstallReq) { ghInstallReq = false; ghInstall(); }
  wdtAdd();
  ghBusy = false;
}

void ghReply() {
  String j = "{\"ok\":true,\"busy\":true}";
  server.send(200, "application/json", j);
}
void handleGhCheck()   { ghCheckReq = true;   ghStatus = "Checking..."; ghReply(); }
void handleGhInstall() { ghInstallReq = true; ghStatus = "Installing... the device restarts when done"; ghReply(); }
void handleGhAuto() {
  ghAuto = server.hasArg("v") && server.arg("v") == "1";
  Preferences p; p.begin("airfilter",false); p.putBool("ghAuto",ghAuto); p.end();
  server.send(200,"application/json", String("{\"ok\":true,\"auto\":") + (ghAuto?"true":"false") + "}");
}


// Prefers the gzipped dashboard (about a quarter of the size, so it loads
// faster); streamFile() adds "Content-Encoding: gzip" for a .gz file.
void handleRoot() {
  File f = LittleFS.open("/index.html.gz","r");
  if (!f) f = LittleFS.open("/index.html","r");
  if (!f) {
    // No dashboard on the filesystem (first flash, or a partition change wiped it).
    String pg = "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width'>"
      "<title>AirPure</title></head><body style='font-family:sans-serif;max-width:480px;margin:2em auto;padding:0 1em'>"
      "<h2>AirPure " FW_VERSION "</h2><p>The dashboard file isn't installed.</p>";
    if (wifiConnected)
      pg += "<p><a href='/ota/github/dashboard?go=1'>Download it from GitHub</a> (takes ~20 s, then reload)</p>";
    pg += "<p><a href='/upload'>Upload index.html from this computer</a></p>";
    pg += "<p style='color:#666;font-size:13px'>" + storageInfo() + "</p></body></html>";
    server.send(200,"text/html",pg); return;
  }
  server.streamFile(f,"text/html"); f.close();
}

File   fsUploadFile;
String fsUploadErr;          // "" = last upload saved fine
size_t fsUploadWritten = 0;
// Any .html / .htm / .html.gz upload is the dashboard, whatever the browser
// called it (e.g. "index (4).html" after repeated downloads).
String uploadPath(String fn) {
  String l = fn; l.toLowerCase();
  if (l.endsWith(".html.gz") || l.endsWith(".htm.gz")) return "/index.html.gz";
  if (l.endsWith(".html") || l.endsWith(".htm")) return "/index.html";
  if (!fn.startsWith("/")) fn = "/" + fn;
  return fn;
}

void handleFsUpload() {
  HTTPUpload& u = server.upload();
  if (u.status == UPLOAD_FILE_START) {
    String fn = uploadPath(u.filename);
    fsUploadErr = ""; fsUploadWritten = 0;
    if (!fsOk) fsUploadErr = "file storage isn't mounted";
    else {
      fsUploadFile = LittleFS.open(fn, "w");
      if (!fsUploadFile) fsUploadErr = "couldn't create " + fn;
    }
    Serial.printf("Upload start: %s %s\n", fn.c_str(), fsUploadErr.c_str());
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (fsUploadFile) fsUploadWritten += fsUploadFile.write(u.buf, u.currentSize);
  } else if (u.status == UPLOAD_FILE_ABORTED) {
    if (fsUploadFile) fsUploadFile.close();
    fsUploadErr = "upload was interrupted";
  } else if (u.status == UPLOAD_FILE_END) {
    if (fsUploadFile) fsUploadFile.close();
    if (!fsUploadErr.length() && fsUploadWritten != u.totalSize)
      fsUploadErr = "storage full or failing (" + String(fsUploadWritten) + " of " + String(u.totalSize) + " bytes saved)";
    Serial.printf("Upload done: %u bytes, %u saved %s\n", u.totalSize, (unsigned)fsUploadWritten, fsUploadErr.c_str());
    // Keep only one copy of the dashboard so an old one can't shadow the new.
    String fn = uploadPath(u.filename);
    if (fn == "/index.html.gz") LittleFS.remove("/index.html");
    if (fn == "/index.html")    LittleFS.remove("/index.html.gz");
  }
}

void handleCaptive() {
  server.sendHeader("Location","http://192.168.4.1/?tab=network",true);
  server.send(302,"text/plain","");
}

void handleData() {
  uint32_t now = millis();
  bool s1ok = pmsData1.valid && (now-pmsData1.lastGoodMs<STALE_MS);
  bool s2ok = pmsData2.valid && (now-pmsData2.lastGoodMs<STALE_MS);
  int  rpm  = fanRpm>0?fanRpm:(int)((fanDuty/255.0f)*3000);
  float tot = getTotalHrs(), fil = getFilterHrs();
  float fp  = max(0.0f,100.0f-(fil/FILTER_LIFE_HRS*100.0f));
  float fap = max(0.0f,100.0f-(tot/FAN_LIFE_HRS*100.0f));
  bool   apMode = isApMode();
  String devIp  = apMode ? WiFi.softAPIP().toString() : WiFi.localIP().toString();
  int    clients = apMode ? WiFi.softAPgetStationNum() : 0;

  // Frozen duration in seconds
  uint32_t frozenSecs = (vocFrozen && vocFrozenSinceMs>0) ? (now - vocFrozenSinceMs)/1000 : 0;

  String json = "{";
  // Averaged values for display. The fast dispPm* values still drive the fan
  // and the spike detector, so responsiveness is unaffected.
  json += "\"pm1_1\":";         json += String((int)lroundf(avgPre1.mean()));   json += ",";
  json += "\"pm1_25\":";        json += String((int)lroundf(avgPre25.mean()));  json += ",";
  json += "\"pm1_10\":";        json += String((int)lroundf(avgPre10.mean()));  json += ",";
  json += "\"pm2_1\":";         json += String((int)lroundf(postAvg1()));       json += ",";
  json += "\"pm2_25\":";        json += String((int)lroundf(postAvg25()));      json += ",";
  json += "\"pm2_10\":";        json += String((int)lroundf(postAvg10()));      json += ",";
  json += "\"aq\":";            json += String(gasAq,1);               json += ",";
  json += "\"temp\":";          json += String((bmeTemp*9/5)+32,1);    json += ",";
  json += "\"hum\":";           json += String(bmeHum,1);              json += ",";
  json += "\"pressure\":";      json += String(bmePressure,1);         json += ",";
  json += "\"gasFast\":";       json += String((int)gasFast);          json += ",";
  json += "\"gasSlow\":";       json += String((int)gasSlow);          json += ",";
  json += "\"gasRecord\":";     json += String((int)gasRecord);        json += ",";
  json += "\"vocFrozen\":";     json += vocFrozen     ? "true" : "false"; json += ",";
  json += "\"vocFrozenSecs\":"; json += String(frozenSecs);            json += ",";
  json += "\"vocCalibrated\":"; json += vocCalibrated ? "true" : "false"; json += ",";
  json += "\"vocAccumHours\":"; json += String(vocAccumHours,1);       json += ",";
  json += "\"rpm\":";           json += String(rpm);                   json += ",";
  json += "\"duty\":";          json += String(fanDuty);               json += ",";
  json += "\"mode\":";          json += fanAutoMode ? "\"auto\"" : "\"manual\""; json += ",";
  json += "\"fanPerf\":";
  if (fanPerfMode==0) json += "\"silent\"";
  else if (fanPerfMode==2) json += "\"scrub\"";
  else json += "\"normal\"";
  json += ",";
  // PM source
  json += "\"fanPmSrc\":";
  if (fanPmSrc==0) json += "\"pm1\"";
  else if (fanPmSrc==2) json += "\"pm10\"";
  else if (fanPmSrc==3) json += "\"auto\"";
  else json += "\"pm25\"";
  json += ",";
  // Auto-tracking: which PM is currently being chased + delta
  json += "\"fanAutoTracking\":";
  if (fanPmSrc==3) {
    if (fanAutoTracked==0) json += "\"pm1\"";
    else if (fanAutoTracked==2) json += "\"pm10\"";
    else json += "\"pm25\"";
  } else json += "null";
  json += ",";
  json += "\"fanAutoTrackDelta\":"; json += String(fanAutoTrackDelta,1); json += ",";
  json += "\"spike\":";         json += spikeActive ? "true" : "false"; json += ",";
  json += "\"s1ok\":";          json += s1ok ? "true" : "false";       json += ",";
  json += "\"s2ok\":";          json += s2ok ? "true" : "false";       json += ",";
  json += "\"bmeOk\":";         json += bmeOk ? "true" : "false";      json += ",";
  json += "\"pmGain\":";        json += String(pmMatchGain,4);         json += ",";
  json += "\"pmOff\":";         json += String(pmMatchOffset,2);       json += ",";
  json += "\"matchCal\":";      json += matchCalActive?"true":"false"; json += ",";
  json += "\"matchSecs\":";     json += String(matchCalActive ? (MATCH_CAL_MS-(millis()-matchCalStart))/1000 : 0); json += ",";
  json += "\"matchMsg\":\"";    json += matchCalMsg;                   json += "\",";
  json += "\"totalHrs\":";      json += String(tot,1);                 json += ",";
  json += "\"filterHrs\":";     json += String(fil,1);                 json += ",";
  json += "\"filterPct\":";     json += String(fp,1);                  json += ",";
  json += "\"fanPct\":";        json += String(fap,1);                 json += ",";
  json += "\"uptime\":";        json += String(now/1000);              json += ",";
  json += "\"ip\":\"";          json += devIp;                         json += "\",";
  json += "\"rssi\":";          json += String(wifiConnected?WiFi.RSSI():0); json += ",";
  json += "\"name\":\"";        json += jsonEsc(deviceName);           json += "\",";
  json += "\"mdns\":\"";        json += String(mdnsName);              json += "\",";
  json += "\"host\":\"";        json += String(customHost);            json += "\",";
  json += "\"fw\":\"";          json += FW_VERSION;                    json += "\",";
  json += "\"ghRepo\":\"";      json += OTA_GITHUB_REPO;               json += "\",";
  json += "\"ghLatest\":\"";    json += ghLatest;                      json += "\",";
  json += "\"ghStatus\":\"";    json += jsonEsc(ghStatus);                      json += "\",";
  json += "\"ghUpdate\":";      json += ghUpdateAvailable()?"true":"false"; json += ",";
  json += "\"ghAuto\":";        json += ghAuto?"true":"false";         json += ",";
  json += "\"alt\":";           json += String(altitudeM);             json += ",";
  json += "\"apSsid\":\"";      json += jsonEsc(apSSID());              json += "\",";
  json += "\"apMode\":";        json += apMode     ? "true" : "false"; json += ",";
  json += "\"travelMode\":";    json += travelMode ? "true" : "false"; json += ",";
  json += "\"clients\":";       json += String(clients);               json += ",";
  json += "\"wifiResult\":";    json += String(lastWifiResult);        json += ",";
  json += "\"wifiReason\":";    json += String(lastWifiReason);        json += ",";
  json += "\"connectedSsid\":\"";
  if (wifiConnected && connectedNetIdx >= 0) json += jsonEsc(savedNets[connectedNetIdx].ssid);
  json += "\",";
  // Filter efficiency trend — linear regression slope on 7-day daily averages (%/day)
  // Requires at least 3 days of data to be meaningful
  float effTrend = 0.0f;
  int   effTrendDays = h_eff_week_count;
  if (h_eff_week_count >= 3) {
    int n = h_eff_week_count;
    float sx=0,sy=0,sxy=0,sx2=0;
    for(int i=0;i<n;i++){float x=(float)i;float y=h_eff_week[i];sx+=x;sy+=y;sxy+=x*y;sx2+=x*x;}
    float denom = (float)n*sx2 - sx*sx;
    if(fabsf(denom) > 0.001f) effTrend = ((float)n*sxy - sx*sy) / denom;
  }

  json += "\"warmup\":";     json += sensorWarmup ? "true" : "false"; json += ",";
  json += "\"warmupSecs\":"; json += String(warmupSecondsLeft());     json += ",";
  json += "\"effTrend\":";   json += String(effTrend,2);              json += ",";
  json += "\"effTrendDays\":"; json += String(effTrendDays); json += ",";
  json += "\"pmSwap\":";     json += pmSwap ? "true" : "false";
  json += "}";

  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(200,"application/json",json);
}

// WiFi scan — BLOCKED in travel mode
void handleWifiScan() {
  if (travelMode) {
    server.send(403,"application/json","{\"error\":\"travel mode active\"}");
    return;
  }
  wdtDelete();
  int n = WiFi.scanNetworks();
  wdtAdd();
  String json = "[";
  for (int i = 0; i < n; i++) {
    bool saved=false; int failCount=0; int savedIdx=-1;
    for (int s = 0; s < savedNetCount; s++) {
      if (savedNets[s].ssid == WiFi.SSID(i)) {
        saved=true; failCount=savedNets[s].failCount; savedIdx=s; break;
      }
    }
    if (i > 0) json += ",";
    json += "{\"ssid\":\"";   json += jsonEsc(WiFi.SSID(i));
    json += "\",\"rssi\":";   json += String(WiFi.RSSI(i));
    json += ",\"secure\":";   json += (WiFi.encryptionType(i)!=WIFI_AUTH_OPEN)?"true":"false";
    json += ",\"saved\":";    json += saved?"true":"false";
    json += ",\"failCount\":";json += String(failCount);
    json += ",\"savedIdx\":"; json += String(savedIdx);
    json += "}";
  }
  json += "]";
  WiFi.scanDelete();
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(200,"application/json",json);
}

// WiFi connect — BLOCKED in travel mode
void handleWifiConnect() {
  if (travelMode) {
    server.send(403,"application/json","{\"error\":\"travel mode active\"}");
    return;
  }
  if (!server.hasArg("ssid")||!server.hasArg("pass")) {
    server.send(400,"application/json","{\"error\":\"missing ssid or pass\"}"); return;
  }
  String ssid = server.arg("ssid");
  String pass = server.arg("pass");
  int idx = upsertNetwork(ssid, pass);
  pendingConnectSsid = ssid;
  pendingConnectPass = pass;
  pendingConnectIdx  = idx;
  pendingConnect     = true;
  server.send(200,"application/json","{\"ok\":true,\"msg\":\"connecting\"}");
}

void handleWifiForget() {
  if (!server.hasArg("idx")) { server.send(400,"application/json","{\"error\":\"missing idx\"}"); return; }
  int idx = server.arg("idx").toInt();
  if (idx<0||idx>=savedNetCount) { server.send(400,"application/json","{\"error\":\"invalid idx\"}"); return; }
  String ssid = savedNets[idx].ssid;
  if (wifiConnected && connectedNetIdx==idx) { wifiConnected=false; connectedNetIdx=-1; startAP(); }
  removeNetwork(idx);
  String resp = "{\"ok\":true,\"ssid\":\""; resp += jsonEsc(ssid); resp += "\"}";
  server.send(200,"application/json",resp);
}

void handleWifiSaved() {
  String json = "[";
  for (int i = 0; i < savedNetCount; i++) {
    if (i > 0) json += ",";
    json += "{\"idx\":"; json += String(i);
    json += ",\"ssid\":\""; json += jsonEsc(savedNets[i].ssid);
    json += "\",\"failCount\":"; json += String(savedNets[i].failCount);
    json += "}";
  }
  json += "]";
  server.send(200,"application/json",json);
}

// Travel mode toggle — auto-connects when turned OFF
void handleTravelMode() {
  if (!server.hasArg("v")) { server.send(400,"application/json","{\"error\":\"missing v\"}"); return; }
  bool wasTravel = travelMode;
  travelMode = (server.arg("v")=="1" || server.arg("v")=="true");
  saveWifiConfig();
  Serial.printf("Travel mode: %d\n", travelMode);
  if (travelMode && wifiConnected) {
    WiFi.disconnect(); wifiConnected=false; connectedNetIdx=-1; startAP();
  }
  // When turning travel OFF: schedule auto-scan + connect to known networks
  if (wasTravel && !travelMode && savedNetCount > 0) {
    pendingAutoConnect = true;
    Serial.println("Travel mode off — will auto-connect to saved networks");
  }
  server.send(200,"application/json","{\"ok\":true}");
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

void handleFanPmSrc() {
  if (!server.hasArg("v")) { server.send(400,"application/json","{\"error\":\"missing v\"}"); return; }
  String v = server.arg("v");
  if (v=="pm1")       fanPmSrc=0;
  else if (v=="pm10") fanPmSrc=2;
  else if (v=="auto") fanPmSrc=3;
  else                fanPmSrc=1; // pm25 default
  server.send(200,"application/json","{\"ok\":true}");
}

void handleFanPerf() {
  if (!server.hasArg("v")) { server.send(400,"application/json","{\"error\":\"missing v\"}"); return; }
  String v = server.arg("v");
  if (v=="silent")     fanPerfMode=0;
  else if (v=="scrub") fanPerfMode=2;
  else                 fanPerfMode=1;
  server.send(200,"application/json","{\"ok\":true}");
}

// Accumulates raw (uncorrected) readings from both sensors while a match
// calibration is running, then decides what the result means.
void tickMatchCal() {
  if (!matchCalActive) return;
  uint32_t nowMs = millis();

  // Sample once a second. This runs every loop so the timeout is always
  // checked, even when the two sensors never deliver frames on the same pass.
  if (nowMs - mcLastSample >= 1000) {
    mcLastSample = nowMs;
    if (pmsData1.valid && pmsData2.valid) {
      float x = pmsData1.pm25, y = pmsData2.pm25;
      // Post responds a few seconds after pre, so during a fast rise or fall
      // the two are reading different moments in time. Fitting those pairs
      // skews the slope badly. Only take points while things are settled.
      float ref = x > 10.0f ? x : 10.0f;
      bool steady = (mcPrev >= 0) && (fabs(x - mcPrev) / ref < MATCH_STEADY_FRAC);
      mcPrev = x;
      if (steady) {
        mcX += x; mcY += y; mcXX += (double)x*x; mcXY += (double)x*y; matchN++;
        if (x < mcMin) mcMin = x;
        if (x > mcMax) mcMax = x;
      } else {
        mcSkipped++;
      }
    }
  }
  if (nowMs - matchCalStart < MATCH_CAL_MS) return;

  matchCalActive = false;
  if (matchN < 60) {
    snprintf(matchCalMsg,sizeof(matchCalMsg),"Not enough data - check both sensors");
    return;
  }
  // Fitting an intercept needs the input to actually vary. In still clean air
  // every point sits in one tiny cluster and the intercept is meaningless.
  if (mcMax - mcMin < MATCH_MIN_SPAN) {
    snprintf(matchCalMsg,sizeof(matchCalMsg),
      "Too little variation (%.0f-%.0f) - make smoke during the run",mcMin,mcMax);
    Serial.printf("Match cal: span only %.1f\n",mcMax-mcMin);
    return;
  }
  double den = matchN*mcXX - mcX*mcX;
  if (den == 0) { snprintf(matchCalMsg,sizeof(matchCalMsg),"Fit failed"); return; }
  double slope = (matchN*mcXY - mcX*mcY) / den;
  double icept = (mcY - slope*mcX) / matchN;

  if (slope < MATCH_SLOPE_MIN || slope > MATCH_SLOPE_MAX || fabs(icept) > MATCH_OFF_MAX) {
    // Beyond this the sensors aren't merely mismatched - air is reaching one
    // and not the other, which a correction would only disguise.
    snprintf(matchCalMsg,sizeof(matchCalMsg),
      "Out of range (x%.2f %+.0f) - check filter seal",slope,icept);
    Serial.printf("Match cal REJECTED slope %.4f icept %.2f\n",slope,icept);
    return;
  }
  pmMatchGain   = 1.0f/slope;
  pmMatchOffset = icept;
  { Preferences p; p.begin("airfilter",false);
    p.putFloat("pmGain",pmMatchGain); p.putFloat("pmOff",pmMatchOffset); p.end(); }
  snprintf(matchCalMsg,sizeof(matchCalMsg),
    "Done - post was x%.2f %+.1f, corrected over %.0f-%.0f",slope,icept,mcMin,mcMax);
  Serial.printf("Match cal: slope %.4f icept %.2f  gain %.4f off %.2f  span %.0f-%.0f  n=%lu (skipped %lu unsteady)\n",
    slope,icept,pmMatchGain,pmMatchOffset,mcMin,mcMax,(unsigned long)matchN,(unsigned long)mcSkipped);
}

// Swap which physical sensor is pre-filter and which is post-filter.
void handlePmSwap() {
  if (!server.hasArg("v")) { server.send(400,"application/json","{\"error\":\"missing v\"}"); return; }
  bool want = (server.arg("v")=="1" || server.arg("v")=="true");
  if (want != pmSwap) {
    pmSwap = want;
    // Roles changed, so every per-role value now belongs to the other sensor.
    // Start them fresh rather than blending the two sensors' readings.
    pmsData1 = PmsData(); pmsData2 = PmsData();
    seenData1 = seenData2 = false;
    dispPm1_1=dispPm1_25=dispPm1_10=0; dispPm2_1=dispPm2_25=dispPm2_10=0;
    avgPre1.clear(); avgPre25.clear(); avgPre10.clear();
    avgPost1.clear(); avgPost25.clear(); avgPost10.clear();
    accPre1=accPre25=accPre10=0; accPreN=0;
    accPost1=accPost25=accPost10=0; accPostN=0;
    spikeRingIdx=0; spikeRingFill=0; spikeActive=false; spikeClearMs=0;
    matchCalActive=false;
    // The stored match maps post into pre's scale: pre = (post-off)*gain.
    // With the roles reversed the inverse mapping is pre = post/gain + off,
    // i.e. gain' = 1/gain and off' = -off*gain. Keeps an existing calibration valid.
    if (pmMatchGain > 0.0f) {
      float g = pmMatchGain, o = pmMatchOffset;
      pmMatchGain   = 1.0f / g;
      pmMatchOffset = -o * g;
    }
    Preferences p; p.begin("airfilter",false);
    p.putBool("pmSwap",pmSwap);
    p.putFloat("pmGain",pmMatchGain); p.putFloat("pmOff",pmMatchOffset);
    p.end();
    Serial.printf("PM sensors swapped: pre=GPIO%d post=GPIO%d\n",
      pmSwap ? S2_RX : S1_RX, pmSwap ? S1_RX : S2_RX);
  }
  server.send(200,"application/json",pmSwap?"{\"ok\":true,\"swap\":true}":"{\"ok\":true,\"swap\":false}");
}

void handleRecal() {
  gasSlow=gasFast=gasRecord=vocAccumHours=0;
  vocCalibrated=vocFrozen=false;
  vocFrozenSinceMs=0;
  vocDriftIdx=0; vocDriftFull=false;
  memset(vocDriftBuf,0,sizeof(vocDriftBuf));
  vocRecordCandidate=0; vocRecordCandidateMs=0;
  saveVocState();
  server.send(200,"application/json","{\"ok\":true}");
}

void handleRecordReset() {
  gasRecord = 0; vocRecordCandidate = 0; vocRecordCandidateMs = 0;
  saveVocState();
  server.send(200,"application/json","{\"ok\":true}");
}

void handleFilterReset() {
  if (!server.hasArg("confirm")||server.arg("confirm")!="yes") {
    server.send(400,"application/json","{\"error\":\"missing confirm=yes\"}"); return;
  }
  saveRuntime(); filterRuntimeHrs=0; sessionStartMs=millis();
  Preferences p; p.begin("airfilter",false); p.putFloat("filterHrs",0); p.end();
  server.send(200,"application/json","{\"ok\":true}");
}

void handleRename() {
  if (!server.hasArg("name")) { server.send(400,"application/json","{\"error\":\"missing name\"}"); return; }
  String n=server.arg("name"); n.trim();
  if (n.length()<1||n.length()>31) { server.send(400,"application/json","{\"error\":\"name 1-31 chars\"}"); return; }
  n.toCharArray(deviceName,sizeof(deviceName));
  applyHostName();   // a custom network name, if set, is kept
  String mDns=mdnsName;
  Preferences p; p.begin("airfilter",false); p.putString("name",n); p.end();
  if (wifiConnected) startMdns();
  if (isApMode()) {
    String newAp = String(DEVICE_PREFIX) + "-" + deviceName;
    WiFi.softAP(newAp.c_str(), AP_PASS);
    Serial.printf("AP SSID updated to: %s\n", newAp.c_str());
  }
  String resp="{\"ok\":true,\"mdns\":\""; resp+=mDns; resp+="\"}";
  server.send(200,"application/json",resp);
}

void handleFactoryReset() {
  if (!server.hasArg("confirm")||server.arg("confirm")!="yes") {
    server.send(400,"application/json","{\"error\":\"missing confirm=yes\"}"); return;
  }
  server.send(200,"application/json","{\"ok\":true}"); delay(1000);
  Preferences p; p.begin("airfilter",false); p.clear(); p.end();
  Preferences w; w.begin("wificfg",false);   w.clear(); w.end();
  LittleFS.remove("/hist_pm.bin"); LittleFS.remove("/hist_bme.bin");
  LittleFS.remove("/hist_eff_today.bin"); LittleFS.remove("/hist_eff_week.bin");
  WiFi.disconnect(true,true); delay(500); ESP.restart();
}

void handleNotFound() {
  if (isApMode()) {
    server.sendHeader("Location","http://192.168.4.1/?tab=network",true);
    server.send(302,"text/plain",""); return;
  }
  String loc="http://"; loc+=mdnsName; loc+=".local";
  server.sendHeader("Location",loc,true);
  server.send(302,"text/plain","");
}

void handleHistory() {
  String json="{";
  json+="\"pm_ts\":"   +ringTs(h_pm_ts,  h_pm_idx, h_pm_count, PM_HIST_MAX) +",";
  json+="\"pre1\":"    +ringF(h_pre1,    h_pm_idx, h_pm_count, PM_HIST_MAX) +",";
  json+="\"pre25\":"   +ringF(h_pre25,   h_pm_idx, h_pm_count, PM_HIST_MAX) +",";
  json+="\"pre10\":"   +ringF(h_pre10,   h_pm_idx, h_pm_count, PM_HIST_MAX) +",";
  json+="\"post1\":"   +ringF(h_post1,   h_pm_idx, h_pm_count, PM_HIST_MAX) +",";
  json+="\"post25\":"  +ringF(h_post25,  h_pm_idx, h_pm_count, PM_HIST_MAX) +",";
  json+="\"post10\":"  +ringF(h_post10,  h_pm_idx, h_pm_count, PM_HIST_MAX) +",";
  json+="\"bme_ts\":"  +ringTs(h_bme_ts, h_bme_idx,h_bme_count,BME_HIST_MAX)+",";
  json+="\"temp\":"    +ringF(h_temp,    h_bme_idx,h_bme_count,BME_HIST_MAX)+",";
  json+="\"hum\":"     +ringF(h_hum,     h_bme_idx,h_bme_count,BME_HIST_MAX)+",";
  json+="\"press\":"   +ringF(h_press,   h_bme_idx,h_bme_count,BME_HIST_MAX)+",";
  json+="\"gasFast\":" +ringF(h_gasFast, h_bme_idx,h_bme_count,BME_HIST_MAX)+",";
  json+="\"gasSlow\":" +ringF(h_gasSlow, h_bme_idx,h_bme_count,BME_HIST_MAX)+",";
  json+="\"frozen\":"  +ringU8(h_frozen, h_bme_idx,h_bme_count,BME_HIST_MAX);
  json+="}";
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(200,"application/json",json);
}

void handleEffHistory() {
  String json="{\"today_ts\":[";
  int s=h_eff_today_count<EFF_TODAY_MAX?0:h_eff_today_idx;
  for(int i=0;i<h_eff_today_count;i++){int p=(s+i)%EFF_TODAY_MAX;if(i>0)json+=',';json+=String(h_eff_today_ts[p]);}
  json+="],\"today\":[";
  for(int i=0;i<h_eff_today_count;i++){int p=(s+i)%EFF_TODAY_MAX;if(i>0)json+=',';json+=String(h_eff_today[p],1);}
  json+="],\"week_ts\":[";
  for(int i=0;i<h_eff_week_count;i++){if(i>0)json+=',';json+=String(h_eff_week_ts[i]);}
  json+="],\"week\":[";
  for(int i=0;i<h_eff_week_count;i++){if(i>0)json+=',';json+=String(h_eff_week[i],1);}
  json+="]}";
  server.sendHeader("Access-Control-Allow-Origin","*");
  server.send(200,"application/json",json);
}

// ============================================================
// WEB OTA
// ============================================================
bool otaAuthed = false;

void handleOtaPage() {
  if (server.hasArg("pass") && server.arg("pass")==OTA_PASS) otaAuthed=true;
  if (!otaAuthed) {
    server.send(200,"text/html",
      "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width'>"
      "<style>body{font-family:monospace;background:#1a1a2e;color:#eee;display:flex;"
      "align-items:center;justify-content:center;height:100vh;margin:0}"
      "form{background:#16213e;padding:2rem;border-radius:12px;display:flex;"
      "flex-direction:column;gap:1rem;min-width:260px}"
      "input{padding:8px;border-radius:6px;border:1px solid #444;background:#0f3460;"
      "color:#eee;font-family:monospace}"
      "button{padding:10px;border-radius:6px;border:none;background:#e94560;color:#fff;"
      "cursor:pointer;font-family:monospace}</style></head>"
      "<body><form method='GET'><h3 style='margin:0'>OTA Update</h3>"
      "<input name='pass' type='password' placeholder='Password'>"
      "<button type='submit'>Unlock</button></form></body></html>");
    return;
  }
  String ip = wifiConnected ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  String pg = "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width'>"
    "<style>body{font-family:monospace;background:#1a1a2e;color:#eee;padding:2rem;"
    "max-width:480px;margin:0 auto}h2{color:#e94560}h3{color:#a8d8ea;margin-top:1.5rem}"
    ".card{background:#16213e;border-radius:12px;padding:1.5rem;margin-bottom:1rem}"
    "label{display:block;font-size:12px;color:#888;margin-bottom:6px}"
    "input[type=file]{width:100%;padding:8px;border-radius:6px;border:1px solid #444;"
    "background:#0f3460;color:#eee;box-sizing:border-box}"
    "button{margin-top:1rem;width:100%;padding:12px;border-radius:8px;border:none;"
    "background:#e94560;color:#fff;cursor:pointer;font-size:14px;font-family:monospace}"
    "button:hover{background:#c73652}"
    "#status{margin-top:1rem;padding:10px;border-radius:6px;background:#0f3460;"
    "font-size:13px;display:none}"
    "progress{width:100%;margin-top:8px;display:none;border-radius:4px}"
    "a{color:#a8d8ea}</style></head><body>"
    "<h2>&#9889; OTA Update</h2><p style='color:#888;font-size:13px'>Device: <b style='color:#eee'>";
  pg += String(deviceName);
  pg += "</b> IP: <b style='color:#eee'>";
  pg += ip;
  pg += "</b></p>"
    "<div class='card'><h3>Firmware</h3><label>Sketch → Export Compiled Binary</label>"
    "<input type='file' id='fwFile' accept='.bin'>"
    "<button onclick='doUpload(\"fw\")'>&#128640; Flash Firmware</button></div>"
    "<div class='card'><h3>Filesystem</h3><label>LittleFS image containing index.html</label>"
    "<input type='file' id='fsFile' accept='.bin'>"
    "<button onclick='doUpload(\"fs\")'>&#128196; Flash Filesystem</button></div>"
    "<div id='status'></div><progress id='prog' max='100'></progress>"
    "<p style='color:#555;font-size:11px;margin-top:1.5rem'>Device restarts after flashing.</p>"
    "<p><a href='/'>&#8592; Back</a></p>"
    "<script>function doUpload(t){"
    "const f=t==='fw'?document.getElementById('fwFile'):document.getElementById('fsFile');"
    "if(!f.files.length){alert('Select a file');return;}"
    "const file=f.files[0],st=document.getElementById('status'),pg=document.getElementById('prog');"
    "st.style.display='block';pg.style.display='block';"
    "st.textContent='Uploading '+file.name+'...';"
    "const xhr=new XMLHttpRequest();"
    "xhr.upload.onprogress=e=>{if(e.lengthComputable){"
    "const p=Math.round(e.loaded/e.total*100);pg.value=p;"
    "st.textContent='Uploading... '+p+'%';}};"
    "xhr.onload=()=>{if(xhr.status===200){"
    "st.textContent='Done! Rebooting...';pg.value=100;"
    "setTimeout(()=>window.location.href='/',8000);}"
    "else st.textContent='Error: '+xhr.responseText;};"
    "xhr.onerror=()=>{st.textContent='Upload failed';};"
    "const fd=new FormData();fd.append('file',file);"
    "xhr.open('POST',t==='fw'?'/ota/firmware':'/ota/filesystem');xhr.send(fd);}"
    "</script></body></html>";
  server.send(200,"text/html",pg);
}
void handleOtaFirmware(){HTTPUpload& u=server.upload();if(u.status==UPLOAD_FILE_START){if(!Update.begin(UPDATE_SIZE_UNKNOWN,U_FLASH))Update.printError(Serial);}else if(u.status==UPLOAD_FILE_WRITE){if(Update.write(u.buf,u.currentSize)!=u.currentSize)Update.printError(Serial);}else if(u.status==UPLOAD_FILE_END){if(Update.end(true))Serial.printf("OTA fw:%u\n",u.totalSize);else Update.printError(Serial);}}
void handleOtaFirmwareDone(){if(Update.hasError()){server.send(500,"text/plain",Update.errorString());return;}server.send(200,"text/plain","OK");delay(500);ESP.restart();}
void handleOtaFilesystem(){HTTPUpload& u=server.upload();if(u.status==UPLOAD_FILE_START){if(!Update.begin(UPDATE_SIZE_UNKNOWN,U_SPIFFS))Update.printError(Serial);}else if(u.status==UPLOAD_FILE_WRITE){if(Update.write(u.buf,u.currentSize)!=u.currentSize)Update.printError(Serial);}else if(u.status==UPLOAD_FILE_END){if(Update.end(true))Serial.printf("OTA fs:%u\n",u.totalSize);else Update.printError(Serial);}}
void handleOtaFilesystemDone(){if(Update.hasError()){server.send(500,"text/plain",Update.errorString());return;}server.send(200,"text/plain","OK");delay(500);ESP.restart();}

// ============================================================
// DEFERRED WIFI CONNECT
// ============================================================
void processPendingConnect() {
  // Auto-connect after travel mode turned off
  if (pendingAutoConnect && !pendingConnect) {
    pendingAutoConnect = false;
    if (!wifiConnected && savedNetCount > 0) {
      Serial.println("Auto-connecting after travel mode off...");
      // Full scan + up to 3x12s connect attempts can exceed the 30s WDT window,
      // so unsubscribe for the duration rather than panic-rebooting.
      wdtDelete();
      bootConnect();
      wdtAdd();
      if (wifiConnected) startMdns();
    }
    return;
  }
  if (!pendingConnect) return;
  pendingConnect = false;
  wdtDelete();
  bool ok = tryConnect(pendingConnectSsid, pendingConnectPass);
  wdtAdd();
  if (ok) {
    wifiConnected   = true;
    connectedNetIdx = pendingConnectIdx;
    if (pendingConnectIdx >= 0 && pendingConnectIdx < savedNetCount)
      savedNets[pendingConnectIdx].failCount = 0;
    saveWifiConfig();
    WiFi.mode(WIFI_STA);
    Serial.printf("Connected to %s  IP:%s\n",
      pendingConnectSsid.c_str(), WiFi.localIP().toString().c_str());
    startMdns();
    configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  } else {
    incrementFail(pendingConnectIdx);
    Serial.printf("Failed: %s\n", pendingConnectSsid.c_str());
    startAP();
  }
}

// ============================================================
// DEBUG
// ============================================================
uint32_t lastDebug = 0;
void debugDump() {
  if (millis()-lastDebug<DEBUG_MS) return; lastDebug=millis();
  Serial.println("────────────────────────────────");
  // Print raw AND corrected post, plus the live efficiency, so the log can be
  // read on its own without mentally applying the stored correction.
  float _eff = dispPm1_25 > 0 ? (1.0f - postPm25()/dispPm1_25)*100.0f : 0;
  Serial.printf("PM pre:%.0f post:%.0f (raw %.0f) eff:%.0f%% spike:%d\n",
    dispPm1_25, postPm25(), dispPm2_25, _eff, spikeActive);
  // rx = raw bytes arriving on each PMS port. 0 means nothing is reaching the
  // pin at all (power/ground/wiring). Non-zero but pre/post stuck at 0 means
  // bytes arrive but no valid frame parses (baud, noise, wrong wire).
  // rx counts are per GPIO; ok is per role (pre/post), which pmSwap can flip.
  Serial.printf("PMS rx  GPIO%d:%lu  GPIO%d:%lu   ok pre:%d post:%d\n",
    S1_RX, (unsigned long)pmsParser1.rawBytes, S2_RX, (unsigned long)pmsParser2.rawBytes,
    pmsData1.valid, pmsData2.valid);
  Serial.printf("VOC fast:%.0f slow:%.0f rec:%.0f aq:%.1f%% frozen:%d cal:%d bme:%s\n",
    gasFast,gasSlow,gasRecord,gasAq,vocFrozen,vocCalibrated,bmeOk?"OK":"OFFLINE");
  Serial.printf("Fan rpm:%d duty:%d auto:%d perf:%d\n",fanRpm,fanDuty,fanAutoMode,fanPerfMode);
  Serial.printf("WiFi:%s travel:%d nets:%d  pm swap:%d (pre=GPIO%d)\n",wifiConnected?"STA":"AP",travelMode,savedNetCount,pmSwap,pmSwap?S2_RX:S1_RX);
  Serial.println("────────────────────────────────");
}

// ============================================================
// SETUP
// ============================================================
void setup() {
  Serial.begin(115200);
  // Native USB CDC re-enumerates on every reset. Without a pause here the
  // first prints go out before the host has reattached and are lost, which
  // looks like a dead console. 2s is enough for the port to come back.
  delay(2000);
  Serial.println("\n=== Airpure boot ===");

  esp_task_wdt_config_t wdt_cfg={
    .timeout_ms=WDT_TIMEOUT_S*1000,.idle_core_mask=0,.trigger_panic=true};
  esp_task_wdt_reconfigure(&wdt_cfg);
  wdtAdd();

  pinMode(RESET_PIN,INPUT_PULLUP); delay(100);
  if(digitalRead(RESET_PIN)==LOW){
    Serial.println("BOOT held — clearing all prefs");
    Preferences p; p.begin("airfilter",false); p.clear(); p.end();
    Preferences w; w.begin("wificfg",false);   w.clear(); w.end();
    delay(2000); ESP.restart();
  }

  { Preferences p; p.begin("airfilter",true);
    String n=p.getString("name","airfilter");
    n.toCharArray(deviceName,sizeof(deviceName));
    p.getString("host","").toCharArray(customHost,sizeof(customHost));
    ghAuto=p.getBool("ghAuto",false);
    altitudeM=p.getInt("alt",0);
    applyHostName();
    p.end(); }
  Serial.printf("Firmware %s\n", FW_VERSION);

  loadRuntime();
  loadVocState();
  loadWifiConfig();

  esp_flash_get_physical_size(NULL, &flashPhysical);
  Serial.printf("Flash: chip %u MB, firmware built for %u MB\n",
    (unsigned)(flashPhysical/1048576), (unsigned)(ESP.getFlashChipSize()/1048576));
  if (flashPhysical && flashPhysical < ESP.getFlashChipSize())
    Serial.println("!! Flash chip is smaller than the IDE's Flash Size setting - storage and OTA won't work. Use the 4MB / Minimal SPIFFS scheme.");
  fsOk = LittleFS.begin(true);
  if(!fsOk) Serial.println("LittleFS failed");
  else Serial.printf("LittleFS mounted: %u KB used of %u KB\n", (unsigned)(LittleFS.usedBytes()/1024), (unsigned)(LittleFS.totalBytes()/1024));
  loadHistory();
  loadEffHistory();

  // Record WHY the router dropped us. WiFi.status() alone says 6 (disconnected)
  // for a wrong password, a WPA3 mismatch and a weak signal alike; the reason
  // code tells them apart. Registered before the first connect attempt.
  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info){
    uint8_t r = info.wifi_sta_disconnected.reason;
    Serial.printf("WiFi: disconnected, reason %u\n", r);
    // 3 (AUTH_LEAVE) and 8 (ASSOC_LEAVE) are the ESP hanging up by itself -
    // e.g. switching back to hotspot mode after a failed attempt. Keep the
    // router's reason that came before them instead of overwriting it.
    if (r != 3 && r != 8) lastWifiReason = r;
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);

  wdtDelete();
  bootConnect();
  wdtAdd();

  if(wifiConnected){
    configTime(0,0,"pool.ntp.org","time.nist.gov");
    struct tm ti;
    if(getLocalTime(&ti,5000))
      Serial.printf("NTP: %04d-%02d-%02d %02d:%02d\n",
        ti.tm_year+1900,ti.tm_mon+1,ti.tm_mday,ti.tm_hour,ti.tm_min);
    else Serial.println("NTP timeout");
  }

  // mDNS is started after server.begin() further down — registering it before
  // the HTTP server exists means the service record never attaches.

  ArduinoOTA.setHostname(mdnsName);
  ArduinoOTA.setPassword(OTA_PASS);
  ArduinoOTA.setTimeout(30000);
  ArduinoOTA.onStart([](){saveRuntime();saveVocState();saveHistory();saveEffHistory();Serial.println("OTA start");});
  ArduinoOTA.onEnd([](){Serial.println("OTA done");});
  ArduinoOTA.onError([](ota_error_t e){Serial.printf("OTA err[%u]\n",e);});
  ArduinoOTA.begin();

  DustSerial1.begin(9600,SERIAL_8N1,S1_RX,S1_TX);
  DustSerial2.begin(9600,SERIAL_8N1,S2_RX,S2_TX);

#ifndef FAKE_DATA
  Wire.begin(I2C_SDA,I2C_SCL);
  // Non-fatal: if the BME680 is missing the device still boots and serves the
  // dashboard. It just reports the sensor as offline and retries every 30s.
  bmeOk = bme.begin();
  if (bmeOk) {
    bme.setTemperatureOversampling(BME680_OS_8X);
    bme.setHumidityOversampling(BME680_OS_2X);
    bme.setPressureOversampling(BME680_OS_4X);
    bme.setGasHeater(320,150);
    Serial.println("BME680 ready");
  } else {
    Serial.println("BME680 not found — continuing without it (will retry)");
  }
#endif

  ledcAttach(FAN_PWM,FAN_PWM_FREQ,FAN_PWM_RES);
  ledcWrite(FAN_PWM,FAN_MIN_DUTY);
  pinMode(FAN_TACH,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FAN_TACH),tachISR,FALLING);

  server.on("/",           handleRoot);
  server.on("/index.html", handleRoot);
  server.on("/manifest.json",[](){
    File f=LittleFS.open("/manifest.json","r");
    if(!f){server.send(404);return;}
    server.streamFile(f,"application/json");f.close();
  });

  // Captive-portal probe URLs — covers Android, iOS/macOS, Windows, Firefox
  server.on("/generate_204",              handleCaptive);  // Android
  server.on("/gen_204",                   handleCaptive);  // Android (alt)
  server.on("/connectivitycheck",         handleCaptive);
  server.on("/connectivity-check",        handleCaptive);
  server.on("/hotspot-detect.html",       handleCaptive);  // iOS / macOS
  server.on("/library/test/success.html", handleCaptive);  // iOS (alt)
  server.on("/success.txt",               handleCaptive);  // Firefox
  server.on("/canonical.html",            handleCaptive);  // Ubuntu
  server.on("/ncsi.txt",                  handleCaptive);  // Windows
  server.on("/fwlink",                    handleCaptive);  // Windows (alt)
  server.on("/redirect",                  handleCaptive);

  server.on("/data",          handleData);
  server.on("/fan/mode",      handleFanMode);
  server.on("/fan/speed",     handleFanSpeed);
  server.on("/fan/perf",      handleFanPerf);
  server.on("/fan/pmsrc",     handleFanPmSrc);
  server.on("/recal",         handleRecal);
  server.on("/pm/match/start", [](){
    matchCalActive=true; matchCalStart=millis();
    mcX=mcY=mcXX=mcXY=0; matchN=0; mcMin=1e9; mcMax=-1e9;
    mcLastSample=0; mcSkipped=0; mcPrev=-1;
    snprintf(matchCalMsg,sizeof(matchCalMsg),"Measuring...");
    Serial.println("Match cal started");
    server.send(200,"application/json","{\"ok\":true}");
  });
  server.on("/pm/match/cancel", [](){
    matchCalActive=false; matchCalMsg[0]=0;
    server.send(200,"application/json","{\"ok\":true}");
  });
  server.on("/pm/match/reset", [](){
    pmMatchGain=1.0f; pmMatchOffset=0.0f; matchCalActive=false;
    snprintf(matchCalMsg,sizeof(matchCalMsg),"Correction cleared");
    Preferences p; p.begin("airfilter",false); p.putFloat("pmGain",1.0f); p.putFloat("pmOff",0.0f); p.end();
    Serial.println("Match gain reset to 1.0");
    server.send(200,"application/json","{\"ok\":true}");
  });
  server.on("/recal/record",  handleRecordReset);
  server.on("/pm/swap",       handlePmSwap);
  server.on("/warmup/start",  [](){startWarmup();server.send(200,"application/json","{\"ok\":true}");});
  server.on("/filter/reset",  handleFilterReset);
  server.on("/rename",        handleRename);
  server.on("/factory/reset", handleFactoryReset);
  server.on("/history",       handleHistory);
  server.on("/eff/history",   handleEffHistory);

  server.on("/wifi/scan",    handleWifiScan);
  server.on("/wifi/connect", handleWifiConnect);
  server.on("/wifi/forget",  handleWifiForget);
  server.on("/wifi/saved",   handleWifiSaved);
  server.on("/wifi/travel",  handleTravelMode);

    server.on("/history/reset",[](){
    LittleFS.remove("/hist_pm.bin"); LittleFS.remove("/hist_bme.bin");
    h_pm_idx=0;h_pm_count=0;h_bme_idx=0;h_bme_count=0;
    memset(h_pm_ts,0,sizeof(h_pm_ts));memset(h_bme_ts,0,sizeof(h_bme_ts));
    server.send(200,"application/json","{\"ok\":true}");
  });

  server.on("/update",         HTTP_GET,  handleOtaPage);
  server.on("/ota/firmware",   HTTP_POST, handleOtaFirmwareDone,  handleOtaFirmware);
  server.on("/ota/filesystem", HTTP_POST, handleOtaFilesystemDone,handleOtaFilesystem);

  server.on("/hostname",            handleHostname);
  server.on("/weather/alt", [](){   // elevation in metres, -500..9000
    int m = server.hasArg("m") ? server.arg("m").toInt() : 0;
    if (m < -500 || m > 9000) { server.send(400,"application/json","{\"error\":\"-500 to 9000 m\"}"); return; }
    altitudeM = m;
    Preferences p; p.begin("airfilter",false); p.putInt("alt",m); p.end();
    server.send(200,"application/json", "{\"ok\":true,\"alt\":" + String(m) + "}");
  });
  server.on("/ota/github/check",    handleGhCheck);
  server.on("/ota/github/install",  handleGhInstall);
  server.on("/ota/github/auto",     handleGhAuto);
  server.on("/ota/github/dashboard",[](){
    ghDashReq = true; ghStatus = "Downloading dashboard...";
    if (server.hasArg("go"))   // link on the "no dashboard" page
      server.send(200,"text/html","<meta http-equiv='refresh' content='25;url=/'>Downloading the dashboard from GitHub... this page reloads in 25 s.");
    else ghReply();
  });

  server.on("/upload", HTTP_GET, [](){
    // .html files are gzipped in the browser before upload (CompressionStream),
    // so no tools are needed on the computer.
    server.send(200, "text/html",
      "<!DOCTYPE html><meta name='viewport' content='width=device-width'>"
      "<body style='font-family:sans-serif;max-width:480px;margin:2em auto;padding:0 1em'>"
      "<h3>Upload to device</h3><input type='file' id='f'> <button onclick='up()'>Upload</button>"
      "<p id='s'></p><p><a href='/'>Dashboard</a></p><script>"
      "async function up(){const s=document.getElementById('s');let f=document.getElementById('f').files[0];if(!f)return;"
      "let b=f,n=f.name;if(/\\.html?$/i.test(n)&&window.CompressionStream){"
      "b=await new Response(f.stream().pipeThrough(new CompressionStream('gzip'))).blob();n='index.html.gz';}"
      "s.textContent='Uploading '+n+' ('+Math.round(b.size/1024)+' KB)...';"
      "const fd=new FormData();fd.append('f',b,n);"
      "try{const r=await fetch('/upload',{method:'POST',body:fd});s.innerHTML=r.ok?'Uploaded '+n+'. <a href=/>Open dashboard</a>':await r.text();}"
      "catch(e){s.textContent='Failed: '+e;}}</script>");
  });
  server.on("/upload", HTTP_POST, [](){
    if (fsUploadErr.length()) server.send(500, "text/html", "Not saved: " + fsUploadErr + ". " + storageInfo());
    else server.send(200, "text/html", "Uploaded. <a href='/'>Open dashboard</a>");
  }, handleFsUpload);

  server.onNotFound(handleNotFound);
  server.begin();

  // Start mDNS now that the HTTP server is listening. Also hook the GOT_IP
  // event so it re-registers on any future (re)connection — this is the only
  // point where the network stack is guaranteed to have a usable address.
  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info){
    Serial.printf("WiFi: got IP %s — (re)starting mDNS\n",
      WiFi.localIP().toString().c_str());
    wifiConnected = true;
    mdnsStarted   = false;   // force a clean begin()
    startMdns();
  }, ARDUINO_EVENT_WIFI_STA_GOT_IP);

  startMdns();

  Serial.printf("Ready — http://%s.local (%s)\n",mdnsName,
    wifiConnected?WiFi.localIP().toString().c_str():WiFi.softAPIP().toString().c_str());
}

// ============================================================
// LOOP
// ============================================================
void loop() {
  wdtReset();
  if (dnsRunning) dnsServer.processNextRequest();
  server.handleClient();
  ArduinoOTA.handle();
  checkWifi();
  processPendingConnect();
  ghTick();
  if (restartAtMs && (int32_t)(millis() - restartAtMs) >= 0) {
    saveRuntime(); saveVocState(); saveHistory(); saveEffHistory();
    ESP.restart();
  }

  // mDNS health check — if it never came up (or died), keep retrying.
  // A healthy responder is left alone; tearing it down is what breaks it.
  if (wifiConnected && millis() - lastMdnsRefresh >= MDNS_REFRESH_MS) {
    if (!mdnsStarted) {
      Serial.println("mDNS: not running, retrying...");
      startMdns();
    } else {
      lastMdnsRefresh = millis();   // healthy, just reset the timer
    }
  }

  if(Serial.available()){
    char c=Serial.read();
    if(c=='r'){handleRecal();Serial.println("VOC reset");}
    if(c=='d'){lastDebug=0;debugDump();}
    if(c=='t'){travelMode=!travelMode;saveWifiConfig();Serial.printf("Travel:%d\n",travelMode);}
  }

#ifndef FAKE_DATA
  // Each parser stays with its own port (it holds a half-received frame), but
  // the decoded frame goes to whichever role that port currently plays.
  bool newFrame1, newFrame2;
  if (!pmSwap) {
    newFrame1 = pollPms(DustSerial1,pmsParser1,pmsData1);   // GPIO3 -> pre
    newFrame2 = pollPms(DustSerial2,pmsParser2,pmsData2);   // GPIO4 -> post
  } else {
    newFrame1 = pollPms(DustSerial2,pmsParser2,pmsData1);   // GPIO4 -> pre
    newFrame2 = pollPms(DustSerial1,pmsParser1,pmsData2);   // GPIO3 -> post
  }
  smoothPms(newFrame1,newFrame2);
  tickMatchCal();

  uint32_t now=millis();
  if(pmsData1.valid) updateSpike(dispPm1_25);

  if (!isWarming()) {
    pushPmHistory();
    pushBmeHistory();
    if(pmsData1.valid&&pmsData2.valid&&seenData1&&seenData2&&dispPm1_25>=5.0f){
      float e=constrain((1.0f-postPm25()/dispPm1_25)*100.0f,0,100);
      pushEffHistory(e);
    }
  }

  // BME680 — only read when present. If it drops out mid-run, mark it offline
  // and retry the init every 30s so hot-plugging works without a reboot.
  if(now-lastBmeSample>=BME_MS){
    lastBmeSample=now;
    if(bmeOk){
      if(bme.performReading()){
        bmeTemp=bme.temperature; bmeHum=bme.humidity;
        bmePressure=bme.pressure/100.0f; bmeGasRes=bme.gas_resistance;
        updateVoc(bmeGasRes);
      } else {
        bmeOk=false;
        Serial.println("BME680 read failed — marking offline");
      }
    }
  }
  if(!bmeOk && now-lastBmeRetry>=30000UL){
    lastBmeRetry=now;
    if(bme.begin()){
      bme.setTemperatureOversampling(BME680_OS_8X);
      bme.setHumidityOversampling(BME680_OS_2X);
      bme.setPressureOversampling(BME680_OS_4X);
      bme.setGasHeater(320,150);
      bmeOk=true;
      Serial.println("BME680 reconnected");
    }
  }

  static uint32_t lastFanAuto=0;
  if(fanAutoMode&&now-lastFanAuto>=FAN_AUTO_MS){
    lastFanAuto=now;
    if(pmsData1.valid) autoFanControl(dispPm1_1, dispPm1_25, dispPm1_10, spikeActive);
  }

  updateTach();

  if(now-lastRuntimeSave>=RUNTIME_SAVE_MS){
    lastRuntimeSave=now;
    saveRuntime(); saveVocState();
  }
  static uint32_t lastHistSave=0;
  if(now-lastHistSave>=HIST_SAVE_MS){
    lastHistSave=now;
    saveHistory(); saveEffHistory();
  }

  debugDump();
#endif
}