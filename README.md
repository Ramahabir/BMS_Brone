# BRONE V2 Battery Management System

Native ESP-IDF firmware for the BRONE V2 power board. The ESP32-S3 reads the
INA3221 and DS18B20 sensors, manages four MOSFET load switches, and hosts a
local Wi-Fi dashboard. It streams power telemetry at 10 Hz so the connected
phone or laptop can record it as CSV.

## Build and upload

Open this folder in PlatformIO. The environment is `esp32-s3-devkitm-1` with
`framework = espidf`. The build is configured for the tested 4 MB ESP32-S3
module and uses the GPIO assignments in [`src/config.h`](src/config.h).
The ESP-IDF Component Manager installs the LittleFS dependency during the build.

```sh
pio run
pio run -t upload --upload-port COM7
pio device monitor --port COM7 --baud 115200
```

Replace `COM7` with your board's USB port. Close the serial monitor before
uploading again. Standard uploads write the firmware and partition table.
A full-chip erase also clears saved settings and Wi-Fi credentials.

## Open the dashboard

1. Send `wifi` in the USB serial monitor at 115200 baud to retrieve the board's
   SSID and password.
2. Join the `BRONE-xxxxxx` Wi-Fi network.
3. Open [http://192.168.4.1/](http://192.168.4.1/) to view the live charts,
   system status, and power channel readings.

The ESP32 serves the dashboard directly over its own access point. No router,
internet access, or desktop launcher is required. Hardware controls and
calibration remain on the USB console.

To change the password, send `wifi password <new-password>` over USB, using
8–63 printable ASCII characters. Restart the board after it confirms the save,
then reconnect. Send `help` to list the other USB commands.

## Open the USB dashboard

Open [`index.html`](index.html) in Chrome or Edge. Close any serial monitor using
the same port, connect the ESP32-S3 over USB, and click **Hubungkan USB**.
Select the board's serial port and leave the baud rate at **115200**. The page
requests JSON telemetry automatically and works offline.

## Record telemetry

1. Open the Wi-Fi dashboard on your phone or laptop, or connect the USB dashboard
   on your laptop.
2. Select **Rekam CSV**. Each session lasts up to one hour or 36,000 samples.
3. Select **Hentikan**, then **Unduh CSV** to save the file on that device.

Keep the dashboard open and the device connected while recording. The browser
holds the recording in memory until you download it. If the link drops, the
browser stops recording and makes the rows it received available for download.
Reloading or closing the page clears its recording. The ESP32 keeps only the
latest sample for transmission and makes no telemetry writes to flash.
Recordings from older firmware can be exported using that firmware before upgrading.

The CSV's `timestamp` is assigned by the browser on receipt. The board provides
`uptime_ms` and `sample_seq`, which let you check timing and detect missed samples.
Voltage and current are sampled every 100 ms. The DS18B20 updates at 1 Hz, so
successive rows can share the same temperature. Charts refresh about twice a second.

Run `python tools/embed_dashboard.py` after editing `index.html` to update the
dashboard embedded in the firmware.

## Source layout

| File | Purpose |
| --- | --- |
| [`src/config.h`](src/config.h) | GPIO mapping, sensor calibration defaults, and protection thresholds |
| [`src/main.cpp`](src/main.cpp) | Startup, load sequencing, protection logic, RS-485, and USB commands |
| [`src/ina3221_driver.h`](src/ina3221_driver.h) and [`src/ds18b20_driver.h`](src/ds18b20_driver.h) | Voltage, current, and temperature sensor drivers |
| [`src/native_platform.h`](src/native_platform.h) | ESP-IDF hardware access and NVS settings |
| [`src/brone_ap.h`](src/brone_ap.h) | Wi-Fi access point and live telemetry stream |
| [`src/dashboard_assets.h`](src/dashboard_assets.h) | Embedded dashboard HTML, CSS, and JavaScript |
| [`partitions.csv`](partitions.csv) | 4 MB flash layout with the legacy log partition reserved |

## Bench verification

This branch builds with ESP-IDF 6.1.0. On a bench, record for 60 seconds over
Wi-Fi and USB and check for about 600 data rows, 100 ms uptime steps, and any
sample sequence gaps. Disconnect while recording to check that the completed
portion remains downloadable in the browser.
