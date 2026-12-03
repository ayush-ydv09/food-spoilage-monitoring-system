# Phase 1 Hardware Bring-up Log

**Last updated:** 2026-12-03

## Current working path

- ESP32-WROOM acquires DHT22 temperature and relative-humidity readings.
- ESP32 reads the MQ-135 analogue output as raw ADC counts.
- ESP32 connects to Wi-Fi and publishes telemetry through MQTT.
- The browser dashboard receives live telemetry.
- NVS reports healthy in the current firmware telemetry.
- The OLED is optional; the online telemetry path does not depend on it.

## Latest observed telemetry

During the latest bench session, the user observed approximately:

- Temperature: 22.9–23.0 °C
- Relative humidity: 49.8–50.8 %
- MQ-135 median/raw ADC: approximately 64–74 counts in the later test logs
- Wi-Fi RSSI: approximately -53 to -55 dBm
- MQTT status: connected after Wi-Fi connection
- NVS status: `nvs_ok: true`
- Firmware-reported state: `SENSOR WARMING`

These are snapshots from a short bring-up session, not a validated sensor characterization dataset. The ADC readings are uncalibrated raw counts and must not be interpreted as ppm or as a spoilage threshold.

## OLED troubleshooting outcome

The 0.96-inch four-pin SSD1306 I²C OLED was blank during testing.

I²C scanner tests reported no devices found on both tested pin pairs:

- SDA GPIO18 / SCL GPIO19
- SDA GPIO21 / SCL GPIO22

A minimal Adafruit SSD1306 sketch printed `Hello displayed!` to Serial Monitor, but the physical display remained blank. This serial message alone does not prove that the OLED acknowledged I²C traffic or rendered pixels.

**Current decision:** OLED troubleshooting is paused. Continue Phase 1 using the online MQTT dashboard. Do not describe the OLED as confirmed defective; power, pin mapping, soldering, wiring and module condition have not been conclusively isolated.

## Conditioning and experiment status

The firmware telemetry showed `conditioning_done_s` increasing in five-second steps and `nvs_ok: true`. The user manually restarted the ESP32 during troubleshooting; the uptime reset was therefore expected. The conditioning progress appeared to be retained in NVS across those manual restarts.

The MQ-135 conditioning period is 86,400 seconds (24 hours) of credited valid powered-reading time. Keep the sensor powered continuously during conditioning. If power is interrupted, follow the firmware's documented recovery behaviour and verify the counter before proceeding.

The healthy-reference baseline has **not** yet been collected. Do not send `BASELINE_START` until the full conditioning phase is complete and the experimental setup is ready.

## Next actions

1. Leave the OLED disconnected or unused for now.
2. Restore the verified DHT22 and MQ-135 wiring used for online telemetry.
3. Confirm MQ-135 has a regulated 5 V supply with sufficient current and a common ground with the ESP32.
4. Ensure the MQ-135 AO signal is divided safely before GPIO35; never expose the ESP32 ADC input to more than its permitted voltage.
5. Let conditioning complete; monitor `conditioning_done_s`, `nvs_ok`, sensor availability and MQTT packets.
6. Collect the healthy-potato reference only after conditioning and under documented, stable conditions.
7. Preserve raw data and environmental context. No numerical spoilage threshold or validated classifier has been established.

## Validation limitations

The current observations establish basic online telemetry operation during the reported session. They do not establish long-term stability, calibration, gas concentration, microbial spoilage detection, or food safety.
