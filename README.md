# AirPure

Smart air filter monitor built on the **ESP32-C6** with a web dashboard served directly from the device.

## Hardware
- **ESP32-C6** microcontroller
- **2× PMS7003M** particulate matter sensors (pre- and post-HEPA filter)
- **BME680** environmental sensor (temperature, humidity, pressure, VOC)
- **Noctua** fan with PWM control and tach feedback

## Features
- Real-time PM1.0 / PM2.5 / PM10 readings from both sensors
- Filter efficiency calculation (pre vs post HEPA)
- Temperature, humidity, pressure, and VOC/IAQ monitoring
- Fan speed control (Auto / Manual modes)
- 3-hour PM history + 48-hour BME680 history stored in ring buffers
- History persisted to LittleFS (`/hist_pm.bin`, `/hist_bme.bin`)
- NTP time sync — all history timestamps are real Unix epoch
- Spike detection (PM2.5 delta > 50 µg/m³ above rolling average)
- OTA firmware updates via ArduinoOTA
- mDNS — access at `airfilter.local`
- WiFiManager for easy WiFi setup
- PWA-ready web dashboard (installable, dark/light theme, 12/24h time)

## File Structure
```
airfilter.ino       — Main ESP32 firmware
data/
  index.html        — Web dashboard (served via LittleFS)
```

## Setup
1. Install dependencies via Arduino Library Manager:
   - WiFiManager
   - Adafruit BME680
   - ArduinoOTA
   - LittleFS (built-in ESP32 core)

2. Flash `airfilter.ino` via Arduino IDE (board: **ESP32C6 Dev Module**)

3. Upload `data/` folder to LittleFS using the **ESP32 LittleFS Data Upload** tool

4. On first boot, connect to the `AirFilter-Setup` WiFi AP and configure your network

5. Access dashboard at `http://airfilter.local`

## Endpoints
| Endpoint | Method | Description |
|---|---|---|
| `/data` | GET | Live sensor JSON |
| `/history` | GET | PM + BME ring buffer history |
| `/fan/mode` | POST | Set fan mode (auto/manual) |
| `/fan/speed` | POST | Set fan PWM (0–100%) |
| `/recal` | POST | Recalibrate baseline |
| `/filter/reset` | POST | Reset filter life timer |
| `/rename` | POST | Rename device |
| `/wifi/reset` | POST | Reset WiFi config |
| `/factory/reset` | POST | Full factory reset |
| `/history/reset` | POST | Clear stored history |
