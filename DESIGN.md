# Hive sensor — design notes

This document captures the design of a battery-powered beehive sensor that
measures **temperature, humidity and hive sound** and sends a small packet over
**LoRa (915 MHz)** to a yard hub. Hundreds of these may run in a single yard, so
**battery life and reliability matter more than features.**

> **Note on scope.** This file is the original design brief. The firmware that
> actually ships in `firmware/` follows this architecture (deep sleep, Ve-gated
> sensors, bench mode, low-battery back-off) but keeps a compact **ASCII-CSV**
> packet with **6 audio bands** and is **fire-and-forget** (no downlink ACK /
> time-sync), so it is drop-in compatible with the existing hubs, logger and
> dashboard. See the README for the packet format the firmware actually sends.
> The binary packet and ACK/time-sync described in §4–§5 below are the original
> plan, kept here as rationale.

---

## 1. Hardware

| Part | Details |
|---|---|
| MCU + radio | **Heltec Wireless Stick Lite V3** (ESP32-S3FN8, 8 MB flash, 512 KB SRAM, **no PSRAM**, Semtech **SX1262** LoRa, no OLED). USB-C goes through a CP2102 USB-serial chip. |
| Temp/humidity | **SHT3x breakout** (Sensirion SHT30/31) on I2C. Default address **0x44**; its ADDR pin is not connected on this board, so also try **0x45**. |
| Microphone | **INMP441** I2S MEMS mic, 24-bit. **L/R is tied to GND**, so it outputs on the **left** channel. |
| Battery | 1S LiPo, about 66 × 36 × 10 mm, plugged into the Heltec's own SH1.25 battery connector (the Heltec charges it over USB). |
| PCB | Custom carrier board (3D-printed or JLCPCB). The Heltec, SHT3x and INMP441 are soldered directly to it. |

Two carrier-board revisions share this firmware (the sensor pins differ; see
`firmware/pins.h`):

* **PCB v2.2** (default): SDA 6 / SCL 7, mic SD 15 / SCK 48 / WS 47
* **PCB v3b** (build with `-DPCB_V3B`): SDA 33 / SCL 34, mic SD 40 / SCK 39 / WS 38

### Pin map (fixed by the PCB — do not change)

See `firmware/pins.h` for the authoritative list. Summary (v2.2):

| Signal | ESP32-S3 GPIO | Notes |
|---|---|---|
| I2C SDA → SHT3x | **GPIO6** | |
| I2C SCL → SHT3x | **GPIO7** | |
| I2S SD (data) ← INMP441 | **GPIO15** | |
| I2S WS (LRCLK) → INMP441 | **GPIO47** | |
| I2S SCK (BCLK) → INMP441 | **GPIO48** | |
| Sensor power ("Ve"/Vext) | **GPIO36** | **LOW = Ve ON, HIGH = OFF** on Heltec V3. Both sensors are powered only from Ve. |
| Battery voltage | **GPIO1** (ADC1_CH0) | Read through Heltec's divider (390k/100k, about ×4.9). |
| Battery ADC enable | **GPIO37** (ADC_Ctrl) | On this PCB, **LOW = measure** (opposite of stock Heltec). Verify by testing. |
| LED | **GPIO35** | Use only briefly; it costs battery. |
| PRG button | **GPIO0** | Hold at boot to force bench mode. |
| LoRa SX1262 (internal) | NSS 8, SCK 9, MOSI 10, MISO 11, RST 12, BUSY 13, DIO1 14 | Standard Heltec V3 values. |

Notes:
- GPIO15 doubles as a 32 kHz crystal pin. The board doesn't fit that crystal, so using it for I2S is fine.
- Don't use GPIO43/44 (USB serial), GPIO0 (boot strap), or the LoRa pins for anything else.
- The SHT3x sits about 2 mm from the Heltec, so the CPU and radio warm it. **Read the SHT3x first, right after waking, before the radio transmits or anything heavy runs.**

---

## 2. Toolchain

- Arduino framework (arduino-esp32 **3.x**, which has the new `ESP_I2S` / IDF I2S std driver), buildable with `arduino-cli` or PlatformIO.
- Libraries: **RadioLib** (SX1262), **Adafruit_SHT31** (or Sensirion `arduino-i2c-sht3x`), and `arduinoFFT` for the FFT.
- See the README for the exact `arduino-cli` build command.

---

## 3. What one cycle does (normal mode)

1. **Wake** from deep sleep on a timer.
2. **Ve ON** (GPIO36 LOW). Wait about 20 ms.
3. **SHT3x:** one single-shot, high-repeatability measurement. Retry once on a CRC error. On failure, set an error flag and carry on.
4. **Battery:** enable ADC_Ctrl, take about 16 samples with `analogReadMilliVolts`, average them, apply the divider factor, then disable ADC_Ctrl.
5. **Audio** (skip if the battery is low, see §6):
   - Start I2S (16 kHz, 32-bit slots, left channel). INMP441 data is 24-bit, left-justified in 32 bits: shift right by 8.
   - Throw away the first warm-up window: the mic needs about 85 ms to start up, and there's a DC offset at first.
   - Capture several FFT windows. Process each block as it arrives; don't buffer it all. There's no PSRAM.
   - Remove DC, apply a Hann window, FFT each block, and average the power spectra.
   - Compute band levels and the peak frequency.
6. **Ve OFF**, stop I2S.
7. **Build the packet** and **transmit** with RadioLib.
8. **Radio to sleep** (`radio.sleep()`), then **deep sleep** until the next slot.

Target: **under ~4 s awake per cycle** and low deep-sleep current. Turn Wi-Fi and Bluetooth off, and run the CPU at 80 MHz.

---

## 4. Original binary protocol (design reference — not what ships)

The original plan used a 26-byte packed little-endian binary packet
(`magic_ver`, `msg_type`, `node_id`, `seq`, `temp_c_x100`, `rh_x100`,
`batt_mv`, `flags`, `audio_rms_db`, `peak_hz`, `band_db[8]`) with an optional
hub ACK/downlink carrying `unix_time` and a `cmd`/`cmd_arg` for remote config.

The shipped firmware uses a simpler ASCII-CSV packet instead (see README),
because the deployed hubs are fire-and-forget and send no compatible downlink.

---

## 5. Timing and the yard schedule

- Report every **30 minutes** by default (configurable in `config.h`).
- Each node adds **+0…10 % random jitter** per cycle so that many nodes in a yard don't transmit in lock-step.
- The original design also specified ACK-driven time sync and per-node transmit slots inside a 30-minute cycle; that is not used by the shipped fire-and-forget firmware.

---

## 6. Power and battery rules

- Find the right ADC_Ctrl polarity, and the actual divider factor, by comparing with a multimeter. Then set the calibration constant in `config.h`.
- **Battery < 3.50 V:** skip audio (flag it).
- **Battery < 3.40 V:** also double the report interval.
- **Battery < 3.30 V:** send one last packet with the low-battery flag, then sleep for 6 hours at a time, checking the battery each time.
- Before deep sleep, turn Ve off and hold GPIO36 with `gpio_hold_en`, so the sensors stay off through deep sleep.

---

## 7. Bench mode (for building and testing)

Enter bench mode if the **PRG button is held at boot**, or if a `bench` command
arrives on serial within 3 s of boot. In bench mode the device stays awake,
prints a readable line every 5 s (temperature, RH, battery mV, audio level,
peak Hz, bands, and the packet), still transmits each packet over LoRa, and
accepts serial commands at 115200 baud, one per line:

- `id <hex>` — set the node ID override.
- `interval <minutes>` — set the report interval.
- `txpower <dBm>` — set the transmit power.
- `radio` — print the LoRa settings.
- `i2cscan` — list the I2C addresses found.
- `vext on|off` — switch the sensor power.
- `audio raw <seconds>` — stream raw 16-bit PCM in a simple framed format.
- `exit` — run one cycle, then return to normal sleep mode.

Settings are stored in NVS (Preferences).
