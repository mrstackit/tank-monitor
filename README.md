# ESP32 IBC Tank Monitor

Solar-powered ESP32 sketch for measuring an IBC rainwater tank with a DS1603L / DS1603LV1.0 UART sensor.

This is the active firmware. The `ibc_tank_monitor_known_good` folder is a separate backup/reference sketch and is not required for normal use.

## Current Hardware

The current sketch is configured for the simple bare-ESP32 wiring:

- DS1603L VCC -> ESP32 `5V` / `VIN` or a suitable external sensor supply
- DS1603L GND -> ESP32 `GND`
- DS1603L TX -> ESP32 `GPIO4`
- DS1603L RX -> not connected
- Battery divider output -> ESP32 `GPIO33`

The sensor is expected to be powered directly. The active sketch does not use a sensor power switch or hardware profiles. If your sensor is wired to another pin, change `SENSOR_UART_RX_PIN` in `ibc_tank_monitor.ino`.

## Firmware Behavior

On every wake cycle the ESP32:

1. Initializes diagnostics only when `DEBUG_SERIAL` is set to `true` (currently `false` for production without USB).
2. Reads the DS1603L over UART2 on `GPIO4`.
3. Reads the battery voltage on `GPIO33`.
4. Connects to WiFi and MQTT.
5. Syncs time with NTP when possible and formats a Berlin timestamp.
6. Publishes a retained MQTT state payload.
7. Publishes Home Assistant discovery when due.
8. Checks OTA on first boot and then periodically.
9. Publishes a compact retained debug payload.
10. Stops MQTT/WiFi and enters ESP32 timer deep sleep.

When `DEBUG_SERIAL` is enabled, the wake banner is `IBC tank monitor active firmware waking`. With the default `DEBUG_SERIAL = false`, serial logging is compiled to no-ops and diagnostics are primarily available through the MQTT debug topic.

Default wake interval:

- `WAKE_INTERVAL_SECONDS = 5 * 60`

Deep sleep uses:

- `esp_sleep_enable_timer_wakeup(...)`
- `esp_deep_sleep_start()`

`bootCount` is stored in RTC memory, so it should increment across normal deep-sleep wakeups. A full reset, brownout, crash, or power loss can reset or interrupt that sequence.

## Setup

1. Install ESP32 board support in Arduino IDE:
   - Arduino IDE: `Tools > Board > Boards Manager...`
   - Search for `esp32`
   - Install `esp32 by Espressif Systems`
   - Select an ESP32 board, for example `ESP32 Dev Module` or `DOIT ESP32 DEVKIT V1`
2. Install the `PubSubClient` library.
3. Install the `DS1603L` library by wvmarle: https://github.com/wvmarle/Arduino_DS1603L
4. Copy `secrets_example.h` to `secrets.h`.
5. Fill in WiFi and MQTT settings.
6. Adjust calibration constants near the top of `ibc_tank_monitor.ino`.

If compilation fails with `fatal error: WiFi.h: No such file or directory`, the selected board is not an ESP32 board or the ESP32 board package is not installed.

## Calibration

Tank calibration:

- `TANK_USABLE_HEIGHT_MM`
- `TANK_USABLE_LITERS`
- `SENSOR_OFFSET_MM`

Battery calibration:

- `ADC_REFERENCE_VOLTAGE`
- `ADC_MAX_COUNTS`
- `BATTERY_DIVIDER_R1_OHMS`
- `BATTERY_DIVIDER_R2_OHMS`
- `BATTERY_CALIBRATION_FACTOR`

The published `battery_v` value is formatted with two decimal places. Home Assistant discovery also sets `suggested_display_precision` to `2` for the battery entity.

## Sensor Reading

The sketch waits `SENSOR_WARMUP_MS`, then reads the DS1603L until either enough samples are collected or the read timeout expires.

Current defaults:

- UART baud: `9600`
- required valid samples: `3`
- maximum samples: `11`
- early stable target: `3` valid samples within `5 mm`
- accepted range: `20 mm` to `2000 mm`
- invalid/no-frame marker from the library: `65535`
- warmup: `500 ms`
- startup UART flush: up to `128` bytes or `100 ms`
- first frame wait: up to `1000 ms`
- read timeout: `6000 ms`
- sample interval: `120 ms`

Initial `65535` readings are common while the UART stream synchronizes after wakeup. After flushing stale startup bytes, the sketch waits for the first UART frame bytes before calling the DS1603L library. Remaining startup invalid samples are counted and, when `SENSOR_SAMPLE_DEBUG` and serial logging are enabled, logged as a short summary once the first valid sample arrives.

Valid samples are sorted and the median is used. If three recent valid samples are already stable within `5 mm`, the read loop stops early to save wake time. If fewer than three valid samples are collected, the measurement is marked invalid and `sensor_errors` is incremented. In that case the JSON payload keeps the last valid level/percent/liters when available, while `raw_mm` remains `null`.

## MQTT Topics

Retained state payload:

- `home/ibc_tank/state`

Retained debug payload:

- `home/ibc_tank/debug`

Home Assistant discovery prefix:

- `homeassistant`

Useful state fields include:

- `valid`
- `raw_mm`
- `level_mm`
- `level_percent`
- `liters`
- `battery_v`
- `rssi`
- `sensor_errors`
- `sample_count`
- `last_sample_mm`
- `sensor_read_ms`
- `awake_ms`
- `wifi_connect_ms`
- `mqtt_connect_ms`
- `reset_reason`
- `wake_reason`
- `ota_last_result`
- `ota_remote_version`
- `ota_http_code`
- `last_valid_level_mm`
- `last_valid_percent`
- `timestamp_berlin`
- `time_synced`
- `firmware_version`
- `error`
- `boot`

The debug topic is intentionally smaller and is useful when the ESP32 is not connected over USB serial. It reports whether the sensor was valid, whether the state publish succeeded, whether discovery was attempted, the last OTA result, reset/wake reasons, RSSI, battery voltage, free heap, the Berlin timestamp, and timing values.

## WiFi Connect Time

After ESP32 deep sleep, WiFi has to associate again. Around one second is normal, but DHCP can add extra time. To reduce `wifi_connect_ms`, define a static IP in `secrets.h` using values that match your own network:

```cpp
#define WIFI_STATIC_LOCAL_IP "YOUR_ESP32_STATIC_IP"
#define WIFI_STATIC_GATEWAY "YOUR_ROUTER_IP"
#define WIFI_STATIC_SUBNET "255.255.255.0"
#define WIFI_STATIC_DNS1 "YOUR_DNS_SERVER"
#define WIFI_STATIC_DNS2 "OPTIONAL_SECOND_DNS_SERVER"
```

Use an address outside your router's DHCP pool or reserve it in the router. If these values are not defined, the sketch uses DHCP as before.

## Home Assistant Discovery

The sketch publishes retained discovery entities for the main tank, battery, WiFi, timing, OTA, the Berlin timestamp, and the measurement-valid binary sensor.

Discovery is published as a complete block when it is due. This restores all Home Assistant entities in one wake cycle.

Current defaults:

- `DISCOVERY_ENTITIES_PER_WAKE = DISCOVERY_ENTITY_COUNT`
- `DISCOVERY_ENTITY_COUNT = 16`

After all entities have been published, discovery is refreshed every `DISCOVERY_PUBLISH_EVERY_WAKEUPS` wake cycles.

The sketch does not use an MQTT availability topic. Sleeping is expected behavior. Discovery uses `expire_after` of three wake intervals, so Home Assistant should keep the last values during normal sleep and only mark them stale if the node misses several cycles.

## Remote Firmware Update

OTA checks run only after WiFi and MQTT are connected. The first boot after power-on or USB flashing checks immediately; after that the default check interval is:

- `OTA_CHECK_EVERY_WAKEUPS = 12`

With the 5-minute sleep interval, that means roughly once per hour.

The sketch first tries MAC-specific files on the configured OTA HTTP server:

- `http://<OTA_HOST>:<OTA_PORT><OTA_BASE_PATH><ESP_MAC>.version`
- `http://<OTA_HOST>:<OTA_PORT><OTA_BASE_PATH><ESP_MAC>.bin`

The MAC is uppercase and contains no colons, for example `AABBCCDDEEFF.version`. The `.version` file must contain a positive integer. The sketch compares it with `FIRMWARE_VERSION`; if the remote number is higher, it downloads the matching `.bin` file with ESP32 HTTP OTA and restarts after a successful update.

If the MAC-specific version file is not available, the sketch tries fallback files:

- `http://<OTA_HOST>:<OTA_PORT><OTA_BASE_PATH>version.txt`
- `http://<OTA_HOST>:<OTA_PORT><OTA_BASE_PATH>firmware.bin`

When an update is available, the sketch publishes the `updating` OTA state before downloading the firmware.

To publish a new update:

1. Increase `FIRMWARE_VERSION` in the sketch.
2. Compile/export the ESP32 binary.
3. Rename it to `<ESP_MAC>.bin` and put it into the update folder.
4. Put the same version number into `<ESP_MAC>.version`.

Set `OTA_ENABLED` to `false` to disable OTA checks. Set `OTA_USE_MAC_FILENAME` to `false` to use the static filename base from `OTA_STATIC_FILENAME`.

## Sensor Test Notes

The DS1603L is not an air ultrasonic sensor. It must be pressed flat against the outside of the container wall and needs good acoustic coupling to the liquid. A glass, jar, or bottle is often a bad test target because the bottom may be curved, thick, uneven, or have an air gap.

For first tests:

- Use a flat-bottom plastic container or the real IBC wall.
- Place the sensor outside on the lowest flat wall/bottom area with water directly behind it.
- Press it firmly and use coupling gel, water, or a thin smear of silicone between sensor and container so no air remains between them.
- Avoid curved bottle bottoms, double walls, ribs, labels, thick glue, and trapped air.
- Keep the water height above the sensor within the accepted range.

`65535 mm` in debug output means the DS1603L library did not receive a valid measurement frame for that read. If UART data is present but measurements are unstable or invalid, check sensor coupling, placement, and container material.

## Debug Sketches

If the main sketch cannot get valid samples, first upload:

- `ds1603l_raw_test/ds1603l_raw_test.ino`

It prints only the value returned by the DS1603L library.

If needed, use a raw UART dump sketch to check whether bytes are arriving from the sensor. If no bytes appear, check sensor power, common GND, and TX/RX wiring.
