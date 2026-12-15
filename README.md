# BRONE V2 Battery Management System

Native ESP-IDF firmware for the BRONE V2 power board. The ESP32-S3 reads the
INA3221 and DS18B20 sensors, manages four MOSFET load switches, and hosts a
local Wi-Fi dashboard. The board can record telemetry to flash and export it
as CSV.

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
A full-chip erase also clears saved settings, Wi-Fi credentials, and recordings.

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

- Select **Rekam** to start. The ESP32 records at **10 Hz** for up to **one hour**
  or **36,000 samples**, even if the browser disconnects. USB and Wi-Fi telemetry
  also publish at 10 Hz. Telemetry and recordings use the latest available
  sensor readings, which can repeat between hardware conversions.
- Select **Hentikan** to stop early. Once recording stops, select **Unduh CSV**.
- The latest saved recording can be downloaded after reboot. An active session
  stops on reboot, and a sudden power loss can lose recent samples between
  flash syncs, which occur every eight seconds during normal recording.
- **Rekam baru** asks for confirmation before replacing the previous recording.

CSV timestamps are relative to the session start and device boot. The firmware
does not assign wall-clock timestamps.

When upgrading from the 2 Hz layout, export the old CSV before uploading. The
LittleFS partition moves to `0x160000`. Erase the new log region (offset
`0x160000`, length `0x2A0000`) before the first boot with the new layout so the
firmware can initialize it. Erasing only this region preserves NVS settings.

## Source layout

| File | Purpose |
| --- | --- |
| [`src/config.h`](src/config.h) | GPIO mapping, sensor calibration defaults, and protection thresholds |
| [`src/main.cpp`](src/main.cpp) | Startup, load sequencing, protection logic, RS-485, and USB commands |
| [`src/ina3221_driver.h`](src/ina3221_driver.h) and [`src/ds18b20_driver.h`](src/ds18b20_driver.h) | Voltage, current, and temperature sensor drivers |
| [`src/native_platform.h`](src/native_platform.h) | ESP-IDF hardware access and NVS settings |
| [`src/brone_ap.h`](src/brone_ap.h) | Wi-Fi access point, HTTP endpoints, LittleFS recorder, and CSV streaming |
| [`src/dashboard_assets.h`](src/dashboard_assets.h) | Embedded dashboard HTML, CSS, and JavaScript |
| [`partitions.csv`](partitions.csv) | 4 MB flash layout with a dedicated 2,688 KiB LittleFS log partition |

## Bench verification

The native firmware was built with ESP-IDF 6.1.0 and tested on a 4 MB ESP32-S3.
The AP served the dashboard and live telemetry. A short recording produced 13
CSV data rows, and the CSV was still available after reboot. The board reported
no valid DS18B20 readings during that test. A full one-hour run and protection
cutoff under load have yet to be verified.
