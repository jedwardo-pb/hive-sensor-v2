#pragma once
// ---------------------------------------------------------------------------
// Pin map for the hive sensor carrier PCB.
// Board: Heltec Wireless Stick Lite V3 (ESP32-S3FN8, SX1262, no OLED).
// These are FIXED BY THE PCB - do not change without changing the board.
//
// TWO BOARD REVISIONS share this firmware; the SENSOR pins differ.
//   * default            -> PCB v2.2  (SDA 6/SCL 7, mic SD15/SCK48/WS47)   e.g. V1-1
//   * build -DPCB_V3B    -> PCB v3b   (SDA33/SCL34, mic SD40/SCK39/WS38)   e.g. V2-1
// Ve, battery, LED, PRG and the LoRa pins are identical on both.
// ---------------------------------------------------------------------------

#ifdef PCB_V3B
// ---- PCB v3b "one side" (J2 header row). Pins per the board pin map. --------
// SHT3x temperature/humidity, I2C (Wire1). Pull-ups on the breakout. 0x44 then 0x45.
#define PIN_SHT_SDA       33
#define PIN_SHT_SCL       34
// INMP441 I2S MEMS mic. L/R -> GND, data on the LEFT slot.
#define PIN_MIC_SD        40   // serial data in from the mic
#define PIN_MIC_SCK       39   // bit clock / BCLK
#define PIN_MIC_WS        38   // word select / LRCLK
#else
// ---- PCB v2.2 (original carrier) -------------------------------------------
// SHT3x temperature/humidity, on its own I2C bus (Wire1).
#define PIN_SHT_SDA        6
#define PIN_SHT_SCL        7
// INMP441 I2S MEMS microphone. L/R tied to GND -> data on the LEFT slot.
// (SD doubles as the 32 kHz crystal pin; the board omits that crystal, so it's free.)
#define PIN_MIC_SD        15   // serial data in from the mic
#define PIN_MIC_WS        47   // word select / LRCLK
#define PIN_MIC_SCK       48   // bit clock / BCLK
#endif

// Sensor power. BOTH sensors are powered only from Ve. On Heltec V3: LOW = ON.
#define PIN_VE            36   // Vext control (a.k.a. Ve)
#define VE_ON             LOW
#define VE_OFF            HIGH

// Battery sense through Heltec's 390k/100k divider (~x4.9).
#define PIN_VBAT_ADC       1   // ADC1_CH0
#define PIN_VBAT_CTRL     37   // divider enable. THIS PCB: LOW = measure (opposite of stock
                               // Heltec, which is HIGH). Verified 2026-12-07 with battery_probe:
                               // CTRL_LOW -> 3258mV (matches meter), CTRL_HIGH -> 0.
#define VBAT_CTRL_ON      LOW
#define VBAT_CTRL_OFF     HIGH

// Misc
#define PIN_LED           35   // onboard LED (use sparingly - costs battery)
#define PIN_PRG            0   // PRG button / boot strap (hold at boot for bench mode)

// Onboard SX1262 (standard Heltec Wireless Stick Lite V3 values).
#define PIN_LORA_NSS       8
#define PIN_LORA_SCK       9
#define PIN_LORA_MOSI     10
#define PIN_LORA_MISO     11
#define PIN_LORA_RST      12
#define PIN_LORA_BUSY     13
#define PIN_LORA_DIO1     14
