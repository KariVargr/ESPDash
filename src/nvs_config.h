#pragma once
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// ============================================================
//  nvs_config.h
//  Persists two structs to ESP32 NVS flash:
//
//  CalConfig  — gauge calibration + alert thresholds
//               namespace "espdash", keys "cfg" + "crc"
//               Loaded at boot, saved explicitly via nvsSave()
//
//  CrashLog   — last watchdog/panic event
//               namespace "crash", keys "log" + "valid"
//               Written in the panic callback (ISR context)
//               Read and printed by nvsLoad() on next boot
// ============================================================

// ------------------------------------------------------------
//  CalConfig
// ------------------------------------------------------------
struct CalConfig {
    // Gauge output calibration
    uint8_t  coolant_min_c;       // default 40
    uint8_t  coolant_max_c;       // default 120
    float    oil_psi_max;         // default 100.0
    uint8_t  tach_ppr;            // default 3
    int16_t  oil_lt_temp_min_c;   // default -40  — oil level/temp sensor min
    int16_t  oil_lt_temp_max_c;   // default 150  — oil level/temp sensor max

    // OLED alert thresholds
    uint16_t egt_warn;            // default 700
    uint16_t egt_danger;          // default 815
    uint8_t  oilt_warn;           // default 120
    uint8_t  oilt_danger;         // default 127
    uint8_t  boost_warn_psi;      // default 30
    uint8_t  boost_danger_psi;    // default 35
    uint8_t  iat_warn;            // default 50
    uint8_t  iat_danger;          // default 60

    // Lights thresholds
    float    oil_pressure_low_psi; // default 10.0
    uint8_t  coolant_high_c;       // default 105

    // Feature flags — persisted, take effect after reboot
    bool     feat_vss;             // VSS speed capture (PCNT GPIO 35)
    bool     feat_oil_lt;          // Oil Level/Temp sensor (GPIO 36)
    bool     feat_egt;             // MAX6675 EGT thermocouple (SPI)
    bool     feat_oil_pressure;    // Oil pressure ADC (GPIO 34)
    bool     feat_cantx_kombi1;    // Kombi1 0x320 speed TX to ECU
    bool     feat_cantx_kombi2;    // Kombi2 0x420 temp TX to ECU
    bool     feat_ambient_temp;    // Use IAT as outside temp in Kombi2

    // CAN RX frame enable flags — disable frames your ECU does not broadcast.
    // If ALL five are false AND both cantx flags are false, TWAI is not started.
    bool     feat_can_rpm;         // parse 0x280 Motor1  — RPM + load
    bool     feat_can_temps;       // parse 0x288 Motor2  — coolant + IAT
    bool     feat_can_boost;       // parse 0x290         — MAP / boost kPa
    bool     feat_can_mil;         // parse 0x540         — MIL + cruise flags
    bool     feat_can_torque;      // parse 0x480/0x488   — engine torque

    // OLED layout configuration — sensor assignment per screen
    // Layout: 0=DOUBLE 1=SINGLE 2=WIDE 3=TRIPLE (use LayoutMode enum)
    // Sensor: 0=EGT 1=OILT 2=BOOST 3=IAT 4=RPM 5=TRQ 6=OIL% 7=OILP (use SensorID enum)
    uint8_t  s1_layout;            // OLED1 layout mode
    uint8_t  s2_layout;            // OLED2 layout mode
    uint8_t  s1a;                  // OLED1 primary sensor (panel A)
    uint8_t  s1b;                  // OLED1 secondary sensor (panel B)
    uint8_t  s1c;                  // OLED1 tertiary sensor (TRIPLE panel C / WIDE alt)
    uint8_t  s2a;                  // OLED2 primary sensor
    uint8_t  s2b;                  // OLED2 secondary sensor
    uint8_t  s2c;                  // OLED2 tertiary sensor
    uint8_t  oillvl_warn;          // Oil level warn threshold % (inverted — warn when LOW)
    uint8_t  oillvl_danger;        // Oil level danger threshold %
    bool     s1_wide_right;        // WIDE: true = large panel on right (sensor B dominant)
    bool     s2_wide_right;
    bool     show_bar;             // show 3px threshold bar at bottom of each panel
    bool     boost_bar;            // true = display boost in bar, false = PSI
    bool     oilprs_psi;           // true = display oil pressure in PSI, false = bar

    // Alert thresholds for sensors not covered above
    uint16_t rpm_warn;             // default 4200
    uint16_t rpm_danger;           // default 4500
    uint16_t trq_warn_nm;          // default 380 Nm
    uint16_t trq_danger_nm;        // default 420 Nm
    float    oilprs_warn_psi;      // default 15.0 PSI (inverted — warn when LOW)
    float    oilprs_danger_psi;    // default 7.0 PSI

    // Gauge duty endpoints — tune these against physical needle stops
    // Range: 0–1023 (10-bit LEDC). Cold/zero peg = min, hot/max peg = max.
    uint16_t coolant_duty_min;     // default 0
    uint16_t coolant_duty_max;     // default 1023
    uint16_t oil_duty_min;         // default 0
    uint16_t oil_duty_max;         // default 1023
};

static const CalConfig CAL_DEFAULTS = {
    .coolant_min_c        = 75,
    .coolant_max_c        = 112,
    .oil_psi_max          = 100.0f,
    .tach_ppr             = 3,
    .oil_lt_temp_min_c    = -40,
    .oil_lt_temp_max_c    = 150,
    .egt_warn             = 700,
    .egt_danger           = 815,
    .oilt_warn            = 120,
    .oilt_danger          = 127,
    .boost_warn_psi       = 30,
    .boost_danger_psi     = 35,
    .iat_warn             = 50,
    .iat_danger           = 60,
    .oil_pressure_low_psi = 10.0f,
    .coolant_high_c       = 105,
    // Feature flags — all enabled by default
    .feat_vss            = true,
    .feat_oil_lt         = true,
    .feat_egt            = true,
    .feat_oil_pressure   = false,
    .feat_cantx_kombi1   = false,
    .feat_cantx_kombi2   = false,
    .feat_ambient_temp   = false,

    // CAN RX frame flags — all enabled by default; disable if frame absent on your ECU
    .feat_can_rpm        = true,
    .feat_can_temps      = true,
    .feat_can_boost      = false,
    .feat_can_mil        = true,
    .feat_can_torque     = true,

    // OLED layout defaults — OLED1: WIDE(RPM|TRQ), OLED2: TRIPLE(BST|IAT|OILT)
    .s1_layout           = 2,     
    .s2_layout           = 2,     
    .s1a                 = 0,     
    .s1b                 = 5,     
    .s1c                 = 0,     
    .s2a                 = 1,     
    .s2b                 = 4,     
    .s2c                 = 6,
    .oillvl_warn         = 20,
    .oillvl_danger       = 10,
    .s1_wide_right       = false, // RPM (s1a) is big, on LEFT
    .s2_wide_right       = true,
    .show_bar            = true,
    .boost_bar           = false, // PSI
    .oilprs_psi          = false, // bar
    .rpm_warn            = 4200,
    .rpm_danger          = 4500,
    .trq_warn_nm         = 380,
    .trq_danger_nm       = 420,
    .oilprs_warn_psi     = 15.0f,
    .oilprs_danger_psi   = 7.0f,
    .coolant_duty_min    = 300,
    .coolant_duty_max    = 700,
    .oil_duty_min        = 300,
    .oil_duty_max        = 650
};

extern CalConfig         calCfg;
extern SemaphoreHandle_t calMutex;

// ------------------------------------------------------------
//  CrashLog — written in panic callback, read at next boot
// ------------------------------------------------------------
#define CRASH_TASK_NAME_LEN  16   // matches configMAX_TASK_NAME_LEN

struct CrashLog {
    char     task_name[CRASH_TASK_NAME_LEN]; // hung task name
    uint32_t uptime_s;                       // seconds since boot
    uint8_t  reset_reason;                   // esp_reset_reason_t value
    uint32_t free_heap;                      // bytes free at crash time
    uint32_t crc;                            // CRC32 of above fields
};

// ------------------------------------------------------------
//  API
// ------------------------------------------------------------

// Call once in setup() before tasks start.
// Loads CalConfig from NVS (writes defaults on first boot).
// Reads and prints any stored CrashLog then clears it.
void nvsLoad();

// Persist current calCfg to NVS flash.
void nvsSave();

// Reset calCfg to factory defaults and persist.
void nvsReset();

// Thread-safe snapshot of calCfg under mutex.
CalConfig nvsSnapshot();

// Called from watchdog panic hook — ISR context, no heap, no Serial.
// Writes CrashLog to NVS using raw nvs_ API.
// task_name: pcTaskGetName(nullptr) from the hung task context.
void IRAM_ATTR nvsCrashSave(const char* taskName);
