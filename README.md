# ESP32-S3 IMU Logger

This Rust project reads acceleration and rotation from an ICM-42688-P sensor.
It records all six axes with a timestamp every 2 ms (500 Hz) and sends
10 readings at a time to AWS IoT Core using MQTT.

The LED blinks at 5 Hz. An over-the-air (OTA) update from AWS S3
changes it to 1 Hz while keeping the same sensor settings.

## How it works

- **SPI at 8 MHz** reads sensor data quickly. The sensor signals when
  data is ready and stores readings in a buffer until the ESP32 reads them.
- **Separate tasks** let the ESP32 keep reading the sensor while it
  sends data over Wi-Fi.
- **The RMT hardware timer** controls the LED. It switches the LED
  every 100 ms in V1 and every 500 ms in V2.

## Connections

| ESP32-S3 | Connect to |
|---|---|
| 3V3 and GND | Sensor power and ground |
| GPIO12 | SCLK |
| GPIO11 | MOSI / SDI |
| GPIO13 | MISO / SDO |
| GPIO10 | CS |
| GPIO14 | INT1 |
| GPIO4 | LED through a 330 Ω resistor, cathode to GND |

## Run the tests

Open PowerShell in the folder containing `Cargo.toml`.
These tests need Rust and no hardware.

```powershell
rustc --edition=2021 verify.rs -o verify.exe
.\verify.exe
```

All six software tests passed. They check timing calculations,
timestamps, sensor decoding and MQTT message formatting.

Hardware timing, AWS delivery and OTA still need live testing.

## Build the firmware

With the ESP32 Rust toolchain installed, run the command for
the version you want.

```powershell
# V1 - 5 Hz
cargo +esp build --release

# V2 - 1 Hz
cargo +esp build --release --features v2
```

Both commands use the same output file.
Save V1 before building V2.

## View live data

- **Serial** — Without Wi-Fi settings, read the sensor output
  at 921600 baud.

- **Phone** — Set `WIFI_SSID` and `WIFI_PASSWORD` before building.
  Connect your phone to the same Wi-Fi and open the address
  printed in the serial monitor.

- **AWS** — Set `AWS_HOST` and add your device certificate and
  private key in `certs/` before building.
  Subscribe to `motion/s3-01/imu` to see readings.
  Keep credentials private.

- **OTA** — Set `OTA_PREFIX` before building V1.
  Upload the V2 application image to S3 as `releases/motion-v2.bin`.
  Send its matching presigned URL as plain text to
  `motion/s3-01/update`.
  After reboot, check for 1 Hz on the phone.