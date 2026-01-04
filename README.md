# QT Py SHT45 MQTT

PlatformIO/Arduino project for an Adafruit QT Py ESP32-S3 reading a SHT45 sensor
and publishing values to MQTT under the `sensor/` prefix.

## Topics

The topic format is:

```
sensor/<location>/<type>
```

Examples:
- `sensor/office/temp`
- `sensor/office/humidity`
- `sensor/bedroom/temp`

Use any location label you want; a short slug (e.g. `bedroom`) tends to be
more portable across integrations.

## Setup

1) Install PlatformIO (VS Code extension or CLI).
2) Copy `include/config_example.h` to `include/config.h`.
3) Update `include/config.h` with WiFi/MQTT settings, location, and publish interval.
4) Build and upload:
   - `pio run -t upload`
5) Monitor logs:
   - `pio device monitor -b 115200`

## Notes

- The MQTT password placeholder is `put password here` as requested.
- If `MQTT_USE_SSL` is true, the code uses `setInsecure()` unless you add a CA
  certificate.
