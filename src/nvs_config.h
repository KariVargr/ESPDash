#pragma once
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "config.h"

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
    float    oil_psi_max;         // default 100.0 — gauge full-scale for L293D oil output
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
    uint8_t  coolant_high_c;       // default 105 — NeoPixel temp orange
    uint8_t  coolant_danger_c;     // default 115 — NeoPixel temp red

    // Feature flags — persisted, take effect after reboot
    bool     feat_vss;             // VSS speed capture (PCNT GPIO 35)
    bool     feat_oil_lt;          // Oil Level/Temp sensor (GPIO 36)
    bool     feat_egt;             // MAX6675 EGT thermocouple (SPI)
    bool     feat_cantx_kombi1;    // Kombi1 0x320 speed TX to ECU
    bool     feat_cantx_kombi2;    // Kombi2 0x420 temp TX to ECU
    bool     feat_ambient_temp;    // Use IAT as outside temp in Kombi2

    // CAN RX frame enable flags — disable frames your ECU does not broadcast.
    // If ALL five are false AND both cantx flags are false, TWAI is not started.
    bool     feat_can_rpm;         // parse 0x280 Motor1  — RPM + load
    bool     feat_can_temps;       // parse 0x288 Motor2  — coolant + IAT
    bool     feat_can_boost;       // parse 0x290         — MAP / boost kPa
    bool     feat_can_torque;      // parse 0x480/0x488   — torque, MIL, cruise, glow plug
    bool     feat_can_preheat;     // parse 0x380 Motor3  — VGL_B glow plug preheat needed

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

    // L293D channel function assignments — see CH_FUNC_* in config.h
    // Change via CLI:  out ch1 <id>   (takes effect immediately, no reboot)
    uint8_t  ch1_func;             // default CH_FUNC_COOLANT   (1)
    uint8_t  ch2_func;             // default CH_FUNC_OIL_PRESS (2)
    uint8_t  ch3_func;             // default CH_FUNC_MIL       (3)
    uint8_t  ch4_func;             // default CH_FUNC_CRUISE    (4)

    // Gauge duty endpoints — tune against physical needle stops (0–1023, 10-bit)
    // L293D inverted drive: duty=0 → load ON (max), duty=1023 → load OFF (min)
    uint16_t coolant_duty_min;     // default 300 — cold/zero needle stop
    uint16_t coolant_duty_max;     // default 700 — hot/full needle stop
    uint16_t oil_duty_min;         // default 300
    uint16_t oil_duty_max;         // default 650
    uint16_t boost_duty_min;       // default 0
    uint16_t boost_duty_max;       // default 800
    uint16_t oillvl_duty_min;      // default 0   — 0% level
    uint16_t oillvl_duty_max;      // default 900 — 100% level

    // NeoPixel (WS2812B) — GPIO PIN_NEOPIXEL — independent of L293D channels
    bool     feat_neopixel;        // enable NeoPixel strip (default false)
    uint8_t  neopixel_count;       // LEDs in strip (default 8)
    uint8_t  neopixel_brightness;  // 0-255 brightness (default 128)
    uint8_t  neo_px_func[NEO_MAX_PIXELS]; // per-pixel function — NEO_FUNC_* (see config.h)

    // ADC input channels — 4 generic configurable inputs (ADC1 only)
    // pin:  GPIO number (valid ADC1: 32,33,34,35,36,39)
    // func: ADC_FUNC_* — what physical quantity this channel measures
    // min:  engineering unit value at 0V ADC input (0 ADC counts)
    // max:  engineering unit value at 3.3V ADC input (4095 ADC counts)
    // feat: enable/disable per channel (takes effect immediately, no reboot)
    uint8_t  adc_pin[ADC_CH_COUNT];    // GPIO pin per channel
    uint8_t  adc_func[ADC_CH_COUNT];   // ADC_FUNC_* per channel
    float    adc_min[ADC_CH_COUNT];    // engineering unit at 0V ADC
    float    adc_max[ADC_CH_COUNT];    // engineering unit at 3.3V ADC
    bool     feat_adc[ADC_CH_COUNT];   // enable per channel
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
    .coolant_danger_c     = 115,
    // Feature flags
    .feat_vss            = true,
    .feat_oil_lt         = true,
    .feat_egt            = true,
    .feat_cantx_kombi1   = false,
    .feat_cantx_kombi2   = false,
    .feat_ambient_temp   = false,

    // CAN RX frame flags — all enabled by default; disable if frame absent on your ECU
    .feat_can_rpm        = true,
    .feat_can_temps      = true,
    .feat_can_boost      = false,
    .feat_can_torque     = true,
    .feat_can_preheat    = false,  // opt-in — verify 0x380 on your ECU variant first

    // OLED layout defaults — OLED1: WIDE(EGT|TRQ), OLED2: WIDE(OILT|RPM)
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
    .s1_wide_right       = false, // EGT (s1a=0) is big, on LEFT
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
    // L293D channel function defaults — mirrors old fixed hardware layout
    .ch1_func            = 1,      // CH_FUNC_COOLANT
    .ch2_func            = 2,      // CH_FUNC_OIL_PRESS
    .ch3_func            = 3,      // CH_FUNC_MIL
    .ch4_func            = 4,      // CH_FUNC_CRUISE

    .coolant_duty_min    = 300,
    .coolant_duty_max    = 700,
    .oil_duty_min        = 300,
    .oil_duty_max        = 650,
    .boost_duty_min      = 0,
    .boost_duty_max      = 800,
    .oillvl_duty_min     = 0,
    .oillvl_duty_max     = 900,

    // NeoPixel defaults — strip disabled by default
    // px0=MIL, px1=cruise, px2=glow, px3=preheat, px4=coolant, px5=oil_low, px6-7=none
    .feat_neopixel       = false,
    .neopixel_count      = 8,
    .neopixel_brightness = 128,
    .neo_px_func         = { NEO_FUNC_MIL, NEO_FUNC_CRUISE, NEO_FUNC_GLOW,
                              NEO_FUNC_PREHEAT, NEO_FUNC_COOLANT, NEO_FUNC_OIL_LOW,
                              NEO_FUNC_NONE, NEO_FUNC_NONE },

    // ADC input channel defaults — all disabled; assign and enable via CLI
    // ch0: GPIO34 oil pressure (0-5V sensor via 10k/20k divider → 0-100 PSI)
    // ch1: GPIO32 boost (0-5V sensor → 0-35 PSI)
    // ch2/3: unassigned
    .adc_pin  = { 34,  32,  39,  33 },
    .adc_func = { ADC_FUNC_OIL_PRESS, ADC_FUNC_BOOST, ADC_FUNC_NONE, ADC_FUNC_NONE },
    .adc_min  = { 0.0f, 0.0f, 0.0f, 0.0f },
    .adc_max  = { 100.0f, 35.0f, 100.0f, 100.0f },
    .feat_adc = { false, false, false, false },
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
