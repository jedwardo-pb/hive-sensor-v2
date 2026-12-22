#pragma once
// ---------------------------------------------------------------------------
// Every tunable for the hive sensor lives here.
// Hybrid build: the brief's architecture (deep sleep, bench mode, low-battery
// rules) with the CURRENT network's ASCII-CSV packet, so it is drop-in on the
// existing hubs / server / logger / dashboard.
// ---------------------------------------------------------------------------

// ---- Radio (must bit-match the live network) ------------------------------
// These equal RadioLib's ConfigLoRa_t defaults, which the deployed sensor and
// hubs use; only the frequency and TX power are set explicitly.
#define CFG_LORA_FREQ_MHZ     915.0f   // US 915 MHz ISM (use 868.0 for EU)
#define CFG_LORA_TX_DBM       10       // deployed sensor uses the 10 dBm default; bench 'txpower' overrides
// Bandwidth 125 kHz, SF9, CR 4/7, sync 0x12 (private), preamble 8, CRC on,
// explicit header - all inherited from ConfigLoRa_t defaults, do not diverge.

// ---- Reporting cadence -----------------------------------------------------
#define CFG_REPORT_INTERVAL_MIN   30     // normal report period (bench 'interval' overrides)
#define CFG_INTERVAL_JITTER_PCT   10     // +0..10% random jitter per cycle so nodes don't lock step
#define CFG_ACK_UNUSED            1      // live hubs are fire-and-forget; no downlink ACK/time-sync

// ---- Audio (KEEP the current 6-band format - the logger/dashboard depend on it) ----
#define CFG_MIC_SAMPLE_RATE   16000
#define CFG_MIC_WINDOW        4096       // FFT size: 0.256 s/window, 3.9 Hz bins (matches deployed sensor)
#define CFG_MIC_WARMUP_MS     150        // discard the mic's power-up transient
#define CFG_AUDIO_WINDOWS     8          // ~2 s of analysis per report (8 x 0.256 s)
#define CFG_MIC_DBFS_TO_SPL   120.0      // INMP441 ~-26 dBFS @ 94 dB SPL (uncalibrated estimate)
#define CFG_MIC_FULL_SCALE    8388608.0  // 24-bit full scale
// 6 bands (7 edges). MUST stay equal to AUDIO_BAND_EDGES in logger/hive_logger.py.
#define CFG_AUDIO_BANDS       6
#define CFG_AUDIO_BAND_EDGES  {100, 200, 300, 400, 500, 700, 1000}
#define CFG_PEAK_MIN_HZ       100
#define CFG_PEAK_MAX_HZ       1000

// ---- Battery rules (mV) ----------------------------------------------------
#define CFG_VBAT_MULTIPLIER       4.9    // calibrate against a meter, then set here
#define CFG_BATT_SKIP_AUDIO_MV    3500   // below: skip audio (flag it)
#define CFG_BATT_DOUBLE_INT_MV    3400   // below: also double the report interval
#define CFG_BATT_CRITICAL_MV      3300   // below: one last packet, then sleep 6 h at a time
#define CFG_BATT_CRITICAL_SLEEP_H 6

// ---- Behaviour -------------------------------------------------------------
#define CFG_CPU_MHZ           80         // lower clock to save power; radio/I2S unaffected
#define CFG_SHT_TRY_0X45      1          // ADR floats on this board: fall back to 0x45
#define CFG_BENCH_WAIT_MS     3000       // after boot, listen this long for a 'bench' command
#define CFG_BENCH_PRINT_MS    5000       // bench mode: print a readable line this often
#define CFG_ACK_WIN_MS        0          // no ACK listen window (fire-and-forget on current net)

// ---- NVS (Preferences) -----------------------------------------------------
#define CFG_NVS_NAMESPACE     "hivecfg"
