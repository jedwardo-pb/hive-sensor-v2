# Hive Sensor (V2)

Firmware for a battery-powered **beehive sensor**: it measures temperature,
humidity and in-hive **sound**, then sends a compact packet over **LoRa
(915 MHz)** to a yard hub. It is designed to sleep most of the time so hundreds
of nodes can run in one apiary on small LiPo batteries.

- **MCU / radio:** Heltec Wireless Stick Lite V3 (ESP32-S3 + Semtech SX1262)
- **Sensors:** Sensirion SHT3x (temp/humidity, I2C) + INMP441 (I2S MEMS mic)
- **Power:** deep sleep between reports, Ve-gated sensors, low-battery back-off

See [`DESIGN.md`](DESIGN.md) for the full hardware notes, pin map and design
rationale.

## Repository layout

```
firmware/
  config.h              every tunable (radio, cadence, audio bands, battery rules)
  pins.h                pin map for PCB v2.2 (default) and v3b (-DPCB_V3B)
  hive_sensor_fw.ino    wake -> measure -> send -> sleep, plus bench mode
DESIGN.md               design brief / rationale
```

## Packet format (what the firmware sends)

An ASCII-CSV line over raw LoRa:

```
<HS-id>,<seq>,<tempC>,<humPct>,<battmV>,<dB>|<peakHz>|<b1>|<b2>|<b3>|<b4>|<b5>|<b6>
```

- `HS-id` — `HS-` + the device's WiFi MAC (overridable in NVS via the `id` bench command)
- `seq` — sequence number, increments each report
- `tempC`, `humPct` — SHT3x reading (2 decimals)
- `battmV` — battery millivolts
- `dB` — overall sound level; `peakHz` — strongest frequency in 100–1000 Hz
- `b1..b6` — average level in six audio bands, edges `{100, 200, 300, 400, 500, 700, 1000}` Hz

The audio field is empty when the mic produced no data or audio was skipped on
low battery.

## Radio settings

Raw LoRa (not LoRaWAN): **915.0 MHz**, BW 125 kHz, SF9, CR 4/7, sync word
`0x12` (private), preamble 8, CRC on, 10 dBm to start. These match RadioLib's
`ConfigLoRa_t` defaults; set EU to `868.0` in `config.h`. Any receiver must use
the same settings.

## Build & flash

With [`arduino-cli`](https://arduino.github.io/arduino-cli/) and the Heltec
ESP32 board package installed:

```bash
# default PCB v2.2
arduino-cli compile --fqbn Heltec-esp32:esp32:heltec_wireless_stick_lite_V3 \
  --build-property "compiler.cpp.extra_flags=-DWireless_Stick_Lite_V3" \
  firmware

arduino-cli upload --fqbn Heltec-esp32:esp32:heltec_wireless_stick_lite_V3 \
  -p /dev/ttyUSB0 firmware
```

For the **v3b** carrier, add `-DPCB_V3B` to `compiler.cpp.extra_flags`.

Required libraries: **RadioLib**, **Adafruit SHT31**, **arduinoFFT** (plus the
ESP32 Arduino core 3.x, which provides `ESP_I2S`).

## Bench mode

Hold the **PRG** button at boot, or send `bench` on the serial console
(115200 baud) within 3 s of boot. The device then stays awake, prints readings
every 5 s, and accepts commands: `id`, `interval`, `txpower`, `radio`,
`i2cscan`, `vext on|off`, `audio raw <s>`, `exit`. Settings persist in NVS.

## Related projects

- [hive-sensor-hardware](https://github.com/jedwardo-pb/hive-sensor-hardware) — case and PCB for this sensor
- [hive-sensor-monitor](https://github.com/jedwardo-pb/hive-sensor-monitor) — logger, dashboard and receiver firmware that ingest these packets
- [format-hive-devices](https://github.com/jedwardo-pb/format-hive-devices) — flash / read ID / RFID-tag provisioning station

## License

MIT — see [`LICENSE`](LICENSE).
