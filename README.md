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

## Wiring

![Wiring diagram](docs/wiring.svg)

| Part | Pin | ESP32-C6 |
|---|---|---|
| PMS7003M #1 (pre-HEPA, intake side) | TX (yellow) | GPIO 4 |
| PMS7003M #2 (post-HEPA) | TX (yellow) | GPIO 3 |
| PMS7003M (both) | VCC (red) / GND (black) | 5V / GND |
| PMS7003M (both) | RX (white) | not connected |
| BME680 | VIN / GND | 3V3 / GND |
| BME680 | SDA / SCL | GPIO 6 / GPIO 7 |
| Noctua fan | PWM (blue) | GPIO 2 (25 kHz) |
| Noctua fan | TACH (green) | GPIO 10 (optional 10k pull-up to 3V3) |
| Noctua fan | +12V (yellow) / GND (black) | 12V supply / GND |
| WiFi-reset button (optional) | — | GPIO 9 to GND (DevKit BOOT button) |

Board: **ESP32-C6-DevKitC-1**. Everything except GPIO 9 is on the left header. The board's printed SDA/SCL (GPIO 23/22) are not used; the firmware uses GPIO 6/7.

Tie all grounds together (12V supply, 5V source, ESP32). Never connect fan TACH or PWM to 12V.

### PMS7003M via the G7 4-pin breakout
Each sensor plugs into a G7 adapter board and is wired from its 4-pin header (TX, RX, VCC, GND). Use the pin **marked TX** on the breakout: it is the sensor's output and goes to the ESP32. With the sensor powered, TX idles at ~3.3 V and dips briefly about once a second as frames go out. Leave RX unconnected, since the firmware never sends commands to the sensor.

### Troubleshooting the PM sensors
Serial Monitor (115200) prints `PMS rx s1:… s2:…` every 2 s, which counts the raw bytes received on each port:
- **Stays at 0**: nothing reaches the pin. Check that the TX wire is plugged in, in the right header hole, and that the sensor GND is tied to the ESP32 GND.
- **Climbs ~1000/s with `ok:0`**: the line is carrying noise, not sensor data. GPIO 3 sits right next to the fan PWM on GPIO 2, and 25 kHz crosstalk or a wire in the wrong hole floods the UART. Separate the wires.
- **Climbs ~32/s with `ok:1`**: working.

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
