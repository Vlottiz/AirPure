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
- OTA firmware updates via the Arduino IDE network port or the `/update` web page
- Browser upload of `index.html` / `manifest.json` to LittleFS at `/upload` (no IDE plugin needed)
- Software swap of pre/post sensor roles (Device tab, saved across reboots)
- mDNS — access at `http://airpure-airfilter.local`
- Built-in Wi-Fi manager: up to 3 saved networks, hotspot + captive-portal fallback,
  and the router's reason for a failed connect shown on the Network tab
- PWA-ready web dashboard (installable, dark/light theme, 12/24h time)

## Wiring

![Wiring diagram](docs/wiring.svg)

| Part | Pin | ESP32-C6 |
|---|---|---|
| PMS7003M port 1 (UART1) | TX | GPIO 3 |
| PMS7003M port 2 (UART2) | TX | GPIO 4 |
| PMS7003M (both) | VCC / GND | 5V / GND (RX, SET, RESET unconnected) |
| BME680 | VIN / GND | 3V3 / GND |
| BME680 | SDA / SCL | GPIO 6 / GPIO 7 |
| Noctua fan | PWM (blue) | GPIO 2 (25 kHz) |
| Noctua fan | TACH (green) | GPIO 10 (optional 10k pull-up to 3V3) |
| Noctua fan | +12V (yellow) / GND (black) | 12V supply / GND |
| WiFi-reset button (optional) | — | GPIO 9 to GND (DevKit BOOT button) |

Board: **ESP32-C6-DevKitC-1**. Everything except GPIO 9 is on the left header. The board's printed SDA/SCL (GPIO 23/22) are not used; the firmware uses GPIO 6/7.

### PM sensor pins and roles
The firmware pins must stay `S1_RX = 3` (UART1) and `S2_RX = 4` (UART2): UART2 only works on GPIO 4,
so swapping the two `#define`s takes the sensor on GPIO 3 offline. To change which sensor is
pre-filter and which is post-filter, use **Device tab → Swap pre / post sensors** instead
(endpoint `/pm/swap?v=1`). The swap also inverts the sensor-match correction.

GPIO 3 sits next to the fan PWM on GPIO 2. A wire in the wrong hole or PWM crosstalk floods the UART
with junk (around 1000 bytes/s). The serial debug line `PMS rx GPIO3:… GPIO4:… ok pre:… post:…`
shows bytes received and good frames per pin.

Tie all grounds together (12V supply, 5V source, ESP32). Never connect fan TACH or PWM to 12V.

## File Structure
```
airfilter.ino       — Main ESP32 firmware
data/
  index.html        — Web dashboard (served via LittleFS)
```

## Setup
1. Install via Arduino Library Manager: **Adafruit BME680**, **ArduinoJson**
   (WiFi, WebServer, ESPmDNS, DNSServer, LittleFS, ArduinoOTA and Update come with the ESP32 core).
2. Board: **ESP32C6 Dev Module**. The sketch uses about 97% of the default app partition;
   if it stops fitting, switch to **Partition Scheme → Minimal SPIFFS (1.9MB APP with OTA)**.
3. Flash `airfilter.ino` over USB.
4. On first boot, join the hotspot **`Airpure-airfilter`** (password `12345678`); the captive
   portal opens the dashboard at `192.168.4.1`. Add your network on the Network tab.
5. Upload the dashboard: open `http://<device>/upload` and upload `data/index.html`
   (and `manifest.json` if you have one).
6. Open `http://airpure-airfilter.local`.

### Firmware updates (OTA)
- Arduino IDE: pick the network port for the device.
- Browser: `http://<device>/update`, password `airfilter2024`. Export the binary with
  **Sketch → Export Compiled Binary** and upload only `airfilter.ino.bin`
  (not the bootloader / partitions / merged files).

### Wi-Fi notes
- WPA2 or WPA2/WPA3 mixed, 2.4 GHz. Passwords must be 8–63 characters.
- Wi-Fi 7 routers using MLO on the main SSID may never accept the ESP32-C6 (reason 2, auth timeout).
  Put it on a separate 2.4 GHz IoT / guest SSID with WPA2-Personal (AES) and Wi-Fi 7 mode off.
- Holding GPIO 9 (BOOT) low at power-up clears all settings, including saved networks.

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
| `/wifi/scan` | GET | Scan for networks |
| `/wifi/connect` | POST | Save and connect (`ssid`, `pass`) |
| `/wifi/saved` | GET | List saved networks |
| `/wifi/forget` | POST | Forget a saved network |
| `/pm/swap` | GET | Swap pre/post sensor roles (`v=0/1`) |
| `/upload` | GET/POST | Upload a file to LittleFS |
| `/update` | GET | OTA firmware/filesystem page |
| `/factory/reset` | POST | Full factory reset |
| `/history/reset` | POST | Clear stored history |
