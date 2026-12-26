# QT Py SHT45 MQTT

PlatformIO/Arduino project for an Adafruit QT Py ESP32-S3 reading multiple I2C
sensors and publishing JSON payloads to MQTT under the `sensor/` prefix.

## Topics

The topic format is:

```
sensor/<location>/<channel>
```

Examples:
- `sensor/office/sht4x`
- `sensor/office/lps25`
- `sensor/train-shed/status`

Use any location label you want; a short slug (e.g. `bedroom`) tends to be
more portable across integrations.

Topics now carry JSON objects rather than bare values. Example payloads:

```json
{"temp_c":22.76,"rh_pct":50.21,"health":1}
```

```json
{"sht4x":1,"pmsa003i":0,"lps25":1,"as7341":0}
```

## Setup

1) Install PlatformIO (VS Code extension or CLI).
2) Update the per-location config headers in `include/` as needed.
3) Build and upload the desired deployment environment:
   - `pio run -e office -t upload`
   - `pio run -e train_shed -t upload`
   - `pio run -e chest_freezer -t upload`
4) If you still want a manual one-off build, update `include/config.h` and use:
   - `pio run -e qtpy_esp32s3 -t upload`
5) Monitor logs:
   - `pio device monitor -b 115200`

## New York living room

Copy `include/nyhj-living-room.config.example.h` to
`include/nyhj-living-room.config.h` and fill in the Wi-Fi and MQTT credentials.
The `nyhj_living_room` environment connects to `mqtt.ja4.org` on port `8883`
with certificate-validated TLS and publishes under `sensor/nyhj_living_room/`.
It publishes SHT31 temperature and humidity on `sht31` and LPS25 pressure on
`lps25`.
Build with `pio run -e nyhj_living_room` or add `-t upload` to flash the board.

## Notes

- The MQTT password placeholder is `put password here` as requested.
- Per-device config headers and token files are ignored by Git. Keep secrets out
  of commits and rotate any credentials that have already been exposed.
- If `MQTT_USE_SSL` is true, set `MQTT_ROOT_CA` to the broker CA's PEM
  certificate; connections are certificate-validated and will not use an
  insecure TLS fallback.
