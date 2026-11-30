#pragma once

#include <Arduino.h>
#include <stdint.h>
#include <stdbool.h>

// Firmware identifier for headers and telemetry
constexpr char FW_VERSION[] = "1.0.0-MKRZ";

// ----------------------------------------------------------------------------
// Session Phases (Assigned Scenario: 30 s Episode + 10 min Post-Medication)
// ----------------------------------------------------------------------------
enum SessionPhase : uint8_t {
    PHASE_NONE     = 0,
    PHASE_EPISODE  = 1,   // 30 s during wheezing episode
    PHASE_POST_MED = 2    // 30 s (or configured duration) 10 min post-meds
};

// ----------------------------------------------------------------------------
// Alarm Priority Levels (IEC 60601-1-8 style)
// ----------------------------------------------------------------------------
enum AlarmLevel : uint8_t {
    ALARM_NONE    = 0,
    ALARM_SIGNAL  = 1,    // Technical alert: finger off / poor perfusion
    ALARM_CAUTION = 2,    // Medium priority (guard-banded)
    ALARM_URGENT  = 3     // High priority (guard-banded)
};

// ----------------------------------------------------------------------------
// Storage Formats (Q2 / Q8)
// ----------------------------------------------------------------------------
enum StorageFormat : uint8_t {
    FMT_CSV  = 0,
    FMT_BIN  = 1,
    FMT_BOTH = 2,         // CSV + BIN (default)
    FMT_ALL  = 3          // CSV + BIN + JSON-Lines
};

// ----------------------------------------------------------------------------
// Status / Alarm Bitmask Flags
// ----------------------------------------------------------------------------
constexpr uint8_t FLAG_SPO2_CAUTION    = (1U << 0);
constexpr uint8_t FLAG_SPO2_URGENT     = (1U << 1);
constexpr uint8_t FLAG_HR_HIGH_CAUTION = (1U << 2);
constexpr uint8_t FLAG_HR_HIGH_URGENT  = (1U << 3);
constexpr uint8_t FLAG_HR_LOW_URGENT   = (1U << 4);
constexpr uint8_t FLAG_FINGER_OFF      = (1U << 5);
constexpr uint8_t FLAG_LOW_BAT         = (1U << 6);
constexpr uint8_t FLAG_SIM_MODE        = (1U << 7);

// ----------------------------------------------------------------------------
// Raw PPG Sample (100 Hz)
// ----------------------------------------------------------------------------
struct PpgSample {
    uint16_t ir;
    uint16_t red;
    uint32_t timestamp_ms;
};

// ----------------------------------------------------------------------------
// Processed Vitals Snapshot (1 Hz update)
// ----------------------------------------------------------------------------
struct VitalsSnapshot {
    uint32_t unix_time;
    uint16_t seq;
    uint8_t  hr_bpm;
    uint8_t  spo2_pct;
    uint8_t  rr_bpm;
    uint8_t  quality;      // 0..100
    uint8_t  phase;        // SessionPhase
    uint8_t  flags;        // FLAG_* bitmask
    float    r_ratio;      // Ratio-of-ratios R
    float    vbat;         // Battery voltage (V)
    bool     valid;        // True if finger detected & vitals computed
};

// ----------------------------------------------------------------------------
// Packed Non-Volatile Binary Log Record (20 bytes, CRC-32 protected)
// ----------------------------------------------------------------------------
constexpr uint32_t LOG_RECORD_MAGIC = 0x50504731UL; // "PPG1"

struct __attribute__((packed)) LogRecord {
    uint32_t magic;
    uint32_t unix_time;
    uint16_t seq;
    uint8_t  hr_bpm;
    uint8_t  spo2_pct;
    uint8_t  rr_bpm;
    uint8_t  flags;
    uint8_t  phase;
    uint8_t  quality;
    uint32_t crc32;
};

static_assert(sizeof(LogRecord) == 20, "LogRecord must be 20 bytes packed");

// ----------------------------------------------------------------------------
// Episode vs Post-Medication Comparison Summary (Wertheim et al., 2013)
// ----------------------------------------------------------------------------
struct PhaseStats {
    uint16_t count;
    float    mean_hr;
    float    mean_spo2;
    uint8_t  min_spo2;
    float    mean_rr;
};

struct SessionSummary {
    uint16_t   session_id;
    PhaseStats episode;
    PhaseStats post_med;
};

// ----------------------------------------------------------------------------
// Persistent Configuration (A/B Slot Storage on SD with CRC-32)
// ----------------------------------------------------------------------------
constexpr uint32_t CONFIG_MAGIC = 0x43464731UL; // "CFG1"

struct __attribute__((packed)) SystemConfig {
    uint32_t magic;
    uint32_t seq_num;
    uint16_t log_interval_s;      // Q8: 1..60 s
    uint16_t max_readings;        // Q8: max records per session (1..3600)
    uint8_t  storage_format;      // Q8: StorageFormat
    uint16_t episode_dur_s;       // Default 30 s
    uint16_t post_delay_s;        // Default 600 s (10 min)
    uint16_t post_dur_s;          // Default 30 s
    float    cal_a;               // SpO2 calibration intercept (default 110.0)
    float    cal_b;               // SpO2 calibration slope (default 25.0)
    float    adc_scale;           // Voltage divider factor (1.0 direct, 3.0 w/ 20k/10k)
    uint8_t  hr_err_bpm;          // Q1/Q5 measured HR error (+/- bpm)
    uint8_t  spo2_err_pct;        // Q1/Q5 measured SpO2 error (+/- %)
    uint8_t  spo2_caution_lim;    // Clinical caution threshold (92%)
    uint8_t  spo2_urgent_lim;     // Clinical urgent threshold (90%)
    uint8_t  hr_high_caution_lim; // Pediatric severe wheeze HR (140 bpm)
    uint8_t  hr_high_urgent_lim;  // Pediatric critical HR (180 bpm)
    uint8_t  hr_low_urgent_lim;   // Pediatric bradycardia (60 bpm)
    char     patient_id[12];      // Anonymous patient code (Q4/Ethics)
    uint32_t pin_hash;            // Salted hash of CLI PIN (Q4)
    uint32_t crc32;               // IEEE 802.3 CRC-32 over preceding bytes
};

// ----------------------------------------------------------------------------
// Logger Task Request Queue Items (Sole SD Owner Pattern)
// ----------------------------------------------------------------------------
enum LogCommand : uint8_t {
    LOG_CMD_START_SESSION = 0,
    LOG_CMD_RECORD,
    LOG_CMD_END_SESSION,
    LOG_CMD_SAVE_CONFIG,
    LOG_CMD_LIST_FILES,
    LOG_CMD_DUMP_FILE,
    LOG_CMD_LAST_SUMMARY
};

struct LogRequest {
    LogCommand     cmd;
    uint16_t       session_id;
    SessionPhase   phase;
    VitalsSnapshot vitals;
    char           filename[16];
    void          *done_sem;      // Optional SemaphoreHandle_t for synchronous CLI cmds
};
