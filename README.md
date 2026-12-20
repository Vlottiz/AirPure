# AirPure

Smart air filter monitor built on the **ESP32-C6** with a web dashboard served directly from the device.

## Hardware
- **ESP32-C6** microcontroller
- **2× PMS7003M** particulate matter sensors (pre- and post-HEPA filter)
- **BME680** environmental sensor (temperature, humidity, pressure, VOC)
- **Noctua** fan with PWM control and tach feedback

## Features
- Real-time PM1.0 / PM2.5 / PM10 readings from both sensors
- Filter efficiency calculation (pre vs post HEPA), 24 h graph of 5-minute averages + 7-day daily averages
- Pre/post PM graphs each show the other sensor's PM2.5 as a dashed reference line
- Weather outlook (Zambretti) from barometric pressure and its 3-hour trend
- Temperature, humidity, pressure, and VOC/IAQ monitoring
- Fan speed control (Auto / Manual modes)
- 3-hour PM history + 48-hour BME680 history stored in ring buffers
- History persisted to LittleFS (`/hist_pm.bin`, `/hist_bme.bin`)
- NTP time sync — all history timestamps are real Unix epoch
- Spike detection (PM2.5 delta > 50 µg/m³ above rolling average)
- Updates straight from GitHub releases: Check / Install buttons on the Device tab, optional daily auto-install
- OTA firmware updates via the Arduino IDE network port or the `/update` web page
- Browser upload of `index.html` / `manifest.json` to LittleFS at `/upload` (no IDE plugin needed)
- Software swap of pre/post sensor roles (Device tab, saved across reboots)
- Custom network name: open the dashboard at e.g. `http://vlottizairpure` or `http://vlottizairpure.local` instead of the IP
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
airfilter.ino                 — Main ESP32 firmware
data/
  index.html                  — Web dashboard (served via LittleFS)
.github/workflows/build.yml   — Compile check + release publishing
```

## Setup
1. Install via Arduino Library Manager: **Adafruit BME680**, **ArduinoJson**
   (WiFi, WebServer, ESPmDNS, DNSServer, LittleFS, ArduinoOTA and Update come with the ESP32 core).
2. Board: **ESP32C6 Dev Module**, **Flash Size → 8MB (64Mb)**,
   **Partition Scheme → 8M with spiffs (3MB APP/1.5MB SPIFFS)**.
   The firmware (about 1.45 MB since GitHub updates were added) no longer fits the default 1.2 MB scheme.
3. Flash `airfilter.ino` over USB.

> **Coming from v7.0 or older (default partition scheme)?** Changing the partition scheme can only be
> done over USB, not OTA, and it wipes the LittleFS area: graph history and the uploaded `index.html`.
> Settings, saved Wi-Fi and runtime hours are kept. After flashing, open the device and use the
> *Download it from GitHub* / *Upload index.html* link it shows, or re-upload `data/index.html` at `/upload`.
>
> The ESP32-C6-DevKitC-1 normally has 8 MB flash (module marked **N8**). On a 4 MB board use
> **Minimal SPIFFS (1.9MB APP with OTA)** instead, but its 128 KB filesystem is too small for the
> 137 KB dashboard.
4. On first boot, join the hotspot **`Airpure-airfilter`** (password `12345678`); the captive
   portal opens the dashboard at `192.168.4.1`. Add your network on the Network tab.
5. Upload the dashboard: open `http://<device>/upload` and pick `data/index.html`
   (and `manifest.json` if you have one). The page gzips the HTML in the browser and stores
   `index.html.gz` (≈38 KB instead of ≈155 KB), which the device serves compressed.
6. Open `http://airpure-airfilter.local`.

### Network name
Device tab → **Network Name**, e.g. `VlottizAirpure`. The device restarts and is then reachable as:
- `http://vlottizairpure.local` — mDNS; works on iPhone, Mac, Windows 10+, Linux and most Android browsers.
- `http://vlottizairpure` — the router's DNS (the name is sent as the DHCP hostname; ASUS and other
  dnsmasq-based routers register it) and NetBIOS on Windows (first 15 characters).
  Type `http://` in front, or the browser may run a search instead.

Names are lowercase letters, digits and dashes, up to 31 characters. *Use default name* goes back to
`airpure-<device name>`. Tip: also give the device a DHCP reservation in the router so its IP never changes.

### Updates from GitHub
The device checks `github.com/Vlottiz/AirPure/releases/latest` two minutes after boot and then daily
(set by `OTA_GITHUB_REPO` in `airfilter.ino`). The Device tab → **Updates** card shows the installed and
latest versions, with *Check now*, *Install*, and an *Install automatically* switch (off by default).
Installing downloads `airfilter.ino.bin` and the matching `index.html.gz` over HTTPS (certificate checked),
writes the firmware to the spare OTA slot and restarts. If the download fails, nothing changes.

**The repository must be public** for this to work: GitHub only serves a private repo's release files
to logged-in users, and the device will report *Not found on GitHub*.

To publish a release:
1. Change `#define FW_VERSION "v7.1.0"` in `airfilter.ino` to the new version and commit it.
2. Tag it and push the tag:
   ```bash
   git tag v7.2.0
   git push origin v7.2.0
   ```
3. The *Build firmware* GitHub Action compiles it and creates the release with
   `airfilter.ino.bin`, `index.html.gz`, `index.html` and `version.txt`. It fails if the tag and `FW_VERSION` differ.

Every push and pull request is also compiled by the same workflow, as a build check.

### Weather outlook
The Dashboard tab shows a short-range forecast from the BME680's pressure using the Zambretti method:
sea-level pressure plus its change over the last 3 hours picks one of 26 forecasts, and a fall of 6 hPa
or more in 3 hours shows a storm warning. Enter your elevation on the card so the pressure is corrected
to sea level. Indoor pressure tracks outdoor pressure, so the sensor can stay inside; indoor temperature
and humidity aren't used. It needs 3 hours of history and is a rough guide (no wind direction is used).

### Stored data and flash wear
Graph history lives in fixed-size ring buffers (3 h of PM at 30 s, 48 h of BME680 at 5 min,
24 h of efficiency at 5 min, 7 daily averages), so it never grows; the oldest points are overwritten.
The history files (~27 KB) are written to flash every 5 minutes, and run hours / VOC state to NVS
every minute. Both file systems spread writes across the flash, so this is far inside the flash's
rated ~100,000 erase cycles for many years.

### Firmware updates (manual OTA)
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
| `/hostname` | GET | Set the network name (`h=VlottizAirpure`, empty = default); restarts |
| `/ota/github/check` | GET | Check GitHub for a newer release |
| `/ota/github/install` | GET | Download and install the latest release |
| `/ota/github/auto` | GET | Auto-install on/off (`v=0/1`) |
| `/ota/github/dashboard` | GET | Re-download the dashboard for the installed version |
| `/weather/alt` | GET | Elevation for the weather outlook (`m=` metres) |
| `/factory/reset` | POST | Full factory reset |
| `/history/reset` | POST | Clear stored history |
