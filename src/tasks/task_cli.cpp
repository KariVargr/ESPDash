#include "task_cli.h"
#include "../config.h"
#include "../shared_data.h"
#include "../nvs_config.h"
#include "../task_wdt.h"
#include "../sim_data.h"
#include "task_display.h"
#include <Arduino.h>
#include "esp_system.h"
#include <Preferences.h>

// ── Simulation mode globals ───────────────────────────────────
volatile bool     g_sim_active = false;
DashData          g_sim_data   = {};
SemaphoreHandle_t simMutex     = nullptr;

// ============================================================
//  task_cli.cpp — Serial command interface
//
//  Connect via: pio device monitor  (115200 baud)
//
//  Commands:
//    help              — list all commands
//    show              — live snapshot of all sensor values
//    cal               — list all calibration values
//    cal <field> <val> — set a calibration field and save to NVS
//    reset             — restore factory defaults
//    crash             — reprint last crash log from NVS
//    tasks             — FreeRTOS task health (stack, state, core)
//
//  CLI intentionally does NOT subscribe to the watchdog.
//  It runs at idle priority — never blocks any other task.
// ============================================================

// ── Input buffer ─────────────────────────────────────────────
#define CLI_BUF_LEN  80
static char    buf[CLI_BUF_LEN];
static uint8_t bufPos = 0;

// ── Helpers ──────────────────────────────────────────────────
static void cliPrint(const char* s)  { Serial.print(s); }
static void cliPrintln(const char* s){ Serial.println(s); }

static void prompt() { Serial.print("\r\n> "); }

// ── Command handlers ─────────────────────────────────────────

// ── Display name helpers ──────────────────────────────────────
static const char* sensorName(uint8_t id) {
    switch (id) {
    case SENS_EGT:    return "EGT";
    case SENS_OILT:   return "OILT";
    case SENS_BOOST:  return "BST";
    case SENS_IAT:    return "IAT";
    case SENS_RPM:    return "RPM";
    case SENS_TORQUE: return "TRQ";
    case SENS_OILLVL: return "OIL%";
    case SENS_OILPRS: return "OILP";
    default:          return "?";
    }
}
static const char* layoutName(uint8_t m) {
    switch (m) {
    case LAYOUT_DOUBLE: return "DOUBLE";
    case LAYOUT_SINGLE: return "SINGLE";
    case LAYOUT_WIDE:   return "WIDE";
    case LAYOUT_TRIPLE: return "TRIPLE";
    default:            return "?";
    }
}

static void cmdHelp() {
    cliPrintln("");
    cliPrintln("┌────────────────────────┬──────────────────────────────────────┐");
    cliPrintln("│  help                  │ this list                            │");
    cliPrintln("│  show                  │ live sensor snapshot                 │");
    cliPrintln("│  cal                   │ list thresholds                      │");
    cliPrintln("│  cal <f> <v>           │ set threshold, save to NVS           │");
    cliPrintln("│  disp                  │ list display layout config           │");
    cliPrintln("│  disp <f> <v>          │ set layout field, save               │");
    cliPrintln("│  feat                  │ list feature flags                   │");
    cliPrintln("│  feat <f> <0|1>        │ set flag, save, reboot               │");
    cliPrintln("│  out                   │ list L293D channel assignments       │");
    cliPrintln("│  out ch<1-4> <0-8>     │ assign channel to function, save     │");
    cliPrintln("│  neo                   │ list NeoPixel pixel assignments      │");
    cliPrintln("│  neo px<0-7> <0-7>     │ assign pixel to function, save       │");
    cliPrintln("│  adc                   │ list ADC input channel config        │");
    cliPrintln("│  adc ch<0-3> <sub> <v> │ pin/func/min/max/on/off, save        │");
    cliPrintln("├────────────────────────┼──────────────────────────────────────┤");
    cliPrintln("│  sim                   │ show sim status + injected values    │");
    cliPrintln("│  sim on / sim off      │ enable / disable simulation mode     │");
    cliPrintln("│  sim demo              │ load running-engine test scenario    │");
    cliPrintln("│  sim set <field> <val> │ set one DashData field               │");
    cliPrintln("├────────────────────────┼──────────────────────────────────────┤");
    cliPrintln("│  reset                 │ restore factory defaults             │");
    cliPrintln("│  crash                 │ print last crash log                 │");
    cliPrintln("│  tasks                 │ FreeRTOS task health                 │");
    cliPrintln("│  reboot                │ restart ESP32                        │");
    cliPrintln("└────────────────────────┴──────────────────────────────────────┘");
}

static void cmdShow() {
    DashData d = {};
    xQueuePeek(dashDataQueue, &d, pdMS_TO_TICKS(100));

    cliPrintln("");
    cliPrintln("── CAN RX ──────────────────────────────");
    Serial.printf("  RPM          : %u\n",    d.rpm);
    Serial.printf("  Coolant      : %u °C\n", d.coolant_temp_c);
    Serial.printf("  T_AUS        : %d °C\n", (int)d.iat_c);
    Serial.printf("  MAP          : %u kPa\n",d.map_kpa);
    // Convert MAP kPa to boost PSI gauge pressure
    float boostPSI = ((float)d.map_kpa - 101.325f) * 0.145038f;
    if (boostPSI < 0) boostPSI = 0;
    Serial.printf("  Boost        : %.1f PSI\n", boostPSI);
    static const char* milTypeStr[] = { "none", "Engine Failure", "Emissions Failure", "Too Fast" };
    uint8_t mt = d.mil_type < 4 ? d.mil_type : 0;
    Serial.printf("  MIL          : %s  type=%u (%s)\n",
                  d.mil_on ? "ON" : "off", d.mil_type, milTypeStr[mt]);
    Serial.printf("  Cruise       : %s\n",    d.cruise_on   ? "ON"  : "off");
    Serial.printf("  Preheat      : %s  (VGL_B glow plug preheat needed)\n", d.preheat_on ? "ON" : "off");
    Serial.printf("  Glow plug    : %s\n",                             d.glow_plug_on ? "ON" : "off");

    Serial.printf("  Torque actual : %.0f Nm  (%u%%)\n",
                  d.torque_actual_nm,
                  (uint32_t)d.torque_actual * 100 / 255);
    Serial.printf("  Torque demand : %u%%\n",
                  (uint32_t)d.torque_demand * 100 / 255);
    Serial.printf("  Max torque    : %u Nm  (from Motor5 MUX)\n",
                  d.torque_max_nm);
    cliPrintln("── Sensors ─────────────────────────────");
    Serial.printf("  Oil pressure : %.1f PSI\n",  d.oil_pressure_psi);
    Serial.printf("  Boost ADC    : %.1f PSI\n",  d.boost_psi);
    Serial.printf("  Fuel press   : %.1f PSI\n",  d.fuel_pressure_psi);
    Serial.printf("  Fuel level   : %u %%\n",     d.fuel_level_pct);
    Serial.printf("  EGT          : %.1f °C\n",  d.egt_celsius < 0 ?
                                                 0.0f : d.egt_celsius);
    if (d.egt_celsius < 0)
        Serial.printf("  EGT          : --- (no thermocouple)\n");
    Serial.printf("  Speed (VSS)  : %u km/h\n", d.vss_kmh);
    if (d.oil_temp_c == 0)
        Serial.printf("  Oil temp     : ---  (signal lost)\n");
    else
        Serial.printf("  Oil temp     : %d °C  (Oil sensor)\n",
                      (int)d.oil_temp_c - 40);
    Serial.printf("  Oil level    : %u %%  (Oil sensor)\n", d.oil_level);

    cliPrintln("── Status ──────────────────────────────");
    Serial.printf("  CAN errors   : 0x%02X%s\n", d.can_error_flags,
                  d.can_error_flags ? " ← fault" : "");
    Serial.printf("  Uptime       : %02uh %02um %02us\n",
                  d.timestamp_ms / 3600000,
                  (d.timestamp_ms % 3600000) / 60000,
                  (d.timestamp_ms % 60000)   / 1000);
    Serial.printf("  Free heap    : %u bytes\n", esp_get_free_heap_size());
}

static void cmdCal() {
    CalConfig c = nvsSnapshot();
    cliPrintln("");
    cliPrintln("── Gauge calibration ───────────────────────────────");
    Serial.printf("  coolant_min_c        = %d\n",   c.coolant_min_c);
    Serial.printf("  coolant_max_c        = %d\n",   c.coolant_max_c);
    Serial.printf("  coolant_duty_min     = %u  (duty at cold peg, 0-1023)\n", c.coolant_duty_min);
    Serial.printf("  coolant_duty_max     = %u  (duty at hot peg,  0-1023)\n", c.coolant_duty_max);
    Serial.printf("  oil_psi_max          = %.1f\n", c.oil_psi_max);
    Serial.printf("  oil_duty_min         = %u  (duty at zero PSI, 0-1023)\n", c.oil_duty_min);
    Serial.printf("  oil_duty_max         = %u  (duty at max PSI,  0-1023)\n", c.oil_duty_max);
    Serial.printf("  tach_ppr             = %u\n",   c.tach_ppr);
    Serial.printf("  oil_lt_temp_min_c    = %d\n",   c.oil_lt_temp_min_c);
    Serial.printf("  oil_lt_temp_max_c    = %d\n",   c.oil_lt_temp_max_c);
    cliPrintln("── OLED alert thresholds ───────────────────────────");
    Serial.printf("  egt_warn             = %u °C\n",   c.egt_warn);
    Serial.printf("  egt_danger           = %u °C\n",   c.egt_danger);
    Serial.printf("  oilt_warn            = %u °C\n",   c.oilt_warn);
    Serial.printf("  oilt_danger          = %u °C\n",   c.oilt_danger);
    Serial.printf("  boost_warn_psi       = %u PSI\n",  c.boost_warn_psi);
    Serial.printf("  boost_danger_psi     = %u PSI\n",  c.boost_danger_psi);
    Serial.printf("  iat_warn             = %u °C\n",   c.iat_warn);
    Serial.printf("  iat_danger           = %u °C\n",   c.iat_danger);
    Serial.printf("  rpm_warn             = %u RPM\n",  c.rpm_warn);
    Serial.printf("  rpm_danger           = %u RPM\n",  c.rpm_danger);
    Serial.printf("  trq_warn_nm          = %u Nm\n",   c.trq_warn_nm);
    Serial.printf("  trq_danger_nm        = %u Nm\n",   c.trq_danger_nm);
    Serial.printf("  oillvl_warn          = %u %%  (warn when <)\n",  c.oillvl_warn);
    Serial.printf("  oillvl_danger        = %u %%  (danger when <)\n",c.oillvl_danger);
    Serial.printf("  oilprs_warn_psi      = %.1f PSI  (warn when <)\n",   c.oilprs_warn_psi);
    Serial.printf("  oilprs_danger_psi    = %.1f PSI  (danger when <)\n", c.oilprs_danger_psi);
    cliPrintln("── Light thresholds ────────────────────────────────");
    Serial.printf("  oil_pressure_low_psi = %.1f PSI\n", c.oil_pressure_low_psi);
    Serial.printf("  coolant_high_c       = %u °C   (NeoPixel temp: orange, MIL blink)\n", c.coolant_high_c);
    Serial.printf("  coolant_danger_c     = %u °C   (NeoPixel temp: red)\n",               c.coolant_danger_c);
    cliPrintln("── NeoPixel LED strip (GPIO 4) ─────────────────────");
    Serial.printf("  neopixel_count       = %u     (LEDs in strip)\n",   c.neopixel_count);
    Serial.printf("  neopixel_brightness  = %u     (0-255)\n",           c.neopixel_brightness);
    cliPrintln("  Pixel function assignments: see  neo  command");
    cliPrintln("  Enable/disable strip: feat feat_neopixel 1|0  (reboot required)");
    cliPrintln("");
    cliPrintln("Usage:  cal <field> <value>   e.g.  cal neopixel_brightness 200");
}

// Parse and apply a single "cal field value" command
static void cmdCalSet(const char* field, const char* valStr) {
    float fval = atof(valStr);
    int   ival = atoi(valStr);

    // Take mutex, modify, release, then save
    if (xSemaphoreTake(calMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        cliPrintln("  ERROR: mutex timeout");
        return;
    }

    bool found = true;

    // Gauge calibration
    if      (strcmp(field, "coolant_min_c")        == 0) calCfg.coolant_min_c        = (uint8_t)ival;
    else if (strcmp(field, "coolant_max_c")        == 0) calCfg.coolant_max_c        = (uint8_t)ival;
    else if (strcmp(field, "coolant_duty_min")     == 0) calCfg.coolant_duty_min     = (uint16_t)constrain(ival, 0, 1023);
    else if (strcmp(field, "coolant_duty_max")     == 0) calCfg.coolant_duty_max     = (uint16_t)constrain(ival, 0, 1023);
    else if (strcmp(field, "oil_psi_max")          == 0) calCfg.oil_psi_max          = fval;
    else if (strcmp(field, "oil_duty_min")         == 0) calCfg.oil_duty_min         = (uint16_t)constrain(ival, 0, 1023);
    else if (strcmp(field, "oil_duty_max")         == 0) calCfg.oil_duty_max         = (uint16_t)constrain(ival, 0, 1023);
    else if (strcmp(field, "tach_ppr")             == 0) calCfg.tach_ppr             = (uint8_t)ival;
    else if (strcmp(field, "oil_lt_temp_min_c")    == 0) calCfg.oil_lt_temp_min_c    = (int16_t)ival;
    else if (strcmp(field, "oil_lt_temp_max_c")    == 0) calCfg.oil_lt_temp_max_c    = (int16_t)ival;
    // OLED alert thresholds
    else if (strcmp(field, "egt_warn")             == 0) calCfg.egt_warn             = (uint16_t)ival;
    else if (strcmp(field, "egt_danger")           == 0) calCfg.egt_danger           = (uint16_t)ival;
    else if (strcmp(field, "oilt_warn")            == 0) calCfg.oilt_warn            = (uint8_t)ival;
    else if (strcmp(field, "oilt_danger")          == 0) calCfg.oilt_danger          = (uint8_t)ival;
    else if (strcmp(field, "boost_warn_psi")       == 0) calCfg.boost_warn_psi       = (uint8_t)ival;
    else if (strcmp(field, "boost_danger_psi")     == 0) calCfg.boost_danger_psi     = (uint8_t)ival;
    else if (strcmp(field, "iat_warn")             == 0) calCfg.iat_warn             = (uint8_t)ival;
    else if (strcmp(field, "iat_danger")           == 0) calCfg.iat_danger           = (uint8_t)ival;
    else if (strcmp(field, "rpm_warn")             == 0) calCfg.rpm_warn             = (uint16_t)ival;
    else if (strcmp(field, "rpm_danger")           == 0) calCfg.rpm_danger           = (uint16_t)ival;
    else if (strcmp(field, "trq_warn_nm")          == 0) calCfg.trq_warn_nm          = (uint16_t)ival;
    else if (strcmp(field, "trq_danger_nm")        == 0) calCfg.trq_danger_nm        = (uint16_t)ival;
    else if (strcmp(field, "oillvl_warn")          == 0) calCfg.oillvl_warn          = (uint8_t)ival;
    else if (strcmp(field, "oillvl_danger")        == 0) calCfg.oillvl_danger        = (uint8_t)ival;
    else if (strcmp(field, "oilprs_warn_psi")      == 0) calCfg.oilprs_warn_psi      = fval;
    else if (strcmp(field, "oilprs_danger_psi")    == 0) calCfg.oilprs_danger_psi    = fval;
    // Light thresholds
    else if (strcmp(field, "oil_pressure_low_psi") == 0) calCfg.oil_pressure_low_psi = fval;
    else if (strcmp(field, "coolant_high_c")       == 0) calCfg.coolant_high_c       = (uint8_t)ival;
    else if (strcmp(field, "coolant_danger_c")     == 0) calCfg.coolant_danger_c     = (uint8_t)ival;
    // NeoPixel config
    else if (strcmp(field, "boost_duty_min")       == 0) calCfg.boost_duty_min       = (uint16_t)constrain(ival, 0, 1023);
    else if (strcmp(field, "boost_duty_max")       == 0) calCfg.boost_duty_max       = (uint16_t)constrain(ival, 0, 1023);
    else if (strcmp(field, "oillvl_duty_min")      == 0) calCfg.oillvl_duty_min      = (uint16_t)constrain(ival, 0, 1023);
    else if (strcmp(field, "oillvl_duty_max")      == 0) calCfg.oillvl_duty_max      = (uint16_t)constrain(ival, 0, 1023);
    else if (strcmp(field, "neopixel_count")       == 0) calCfg.neopixel_count       = (uint8_t)constrain(ival, 1, 255);
    else if (strcmp(field, "neopixel_brightness")  == 0) calCfg.neopixel_brightness  = (uint8_t)constrain(ival, 0, 255);
    else { found = false; }

    xSemaphoreGive(calMutex);

    if (!found) {
        Serial.printf("  ERROR: unknown field '%s' — type 'cal' to list\n", field);
        return;
    }

    nvsSave();
    Serial.printf("  OK: %s = %s (saved)\n", field, valStr);
}

static void cmdReset() {
    nvsReset();
    cliPrintln("  Factory defaults restored and saved.");
}

static void cmdCrash() {
    // Re-read crash namespace — nvsLoad clears it on boot so we read directly
    Preferences p;
    p.begin("crash", true);
    bool valid = p.getBool("valid", false);
    if (!valid) {
        p.end();
        cliPrintln("  No crash log stored.");
        return;
    }

    CrashLog log = {};   // uses canonical struct from nvs_config.h
    p.getBytes("log", &log, sizeof(CrashLog));
    p.end();

    const char* reasons[] = {
        "Unknown","PowerOn","ExtPin","SW_reset",
        "Panic/WDT","Int_WDT","Task_WDT","Deepsleep","Brownout","SDIO"
    };
    uint8_t ri = log.reset_reason < 10 ? log.reset_reason : 0;

    cliPrintln("");
    cliPrintln("╔══════════════════════════════════════╗");
    cliPrintln("║         CRASH LOG — LAST REBOOT       ║");
    cliPrintln("╠══════════════════════════════════════╣");
    Serial.printf("║  Reset reason : %-21s║\n", reasons[ri]);
    Serial.printf("║  Hung task    : %-21s║\n", log.task_name);
    Serial.printf("║  Uptime       : %02uh %02um %02us              ║\n",
                  log.uptime_s/3600, (log.uptime_s%3600)/60, log.uptime_s%60);
    Serial.printf("║  Free heap    : %-6u bytes            ║\n", log.free_heap);
    cliPrintln("╚══════════════════════════════════════╝");
}

static void cmdFeat() {
    CalConfig cfg = nvsSnapshot();
    cliPrintln("");
    cliPrintln("── Feature flags (reboot required after change) ────");

    auto yn = [](bool v) { return v ? "ON " : "off"; };
    Serial.printf("  feat_vss             = %s  VSS speed capture (PCNT GPIO 35)\n",         yn(cfg.feat_vss));
    Serial.printf("  feat_oil_lt          = %s  Oil Level/Temp sensor (GPIO 36)\n",           yn(cfg.feat_oil_lt));
    Serial.printf("  feat_egt             = %s  EGT thermocouple MAX6675 (SPI)\n",           yn(cfg.feat_egt));
    Serial.printf("  feat_cantx_kombi1    = %s  Kombi1 0x320 speed TX (needs feat_vss)\n",  yn(cfg.feat_cantx_kombi1));
    Serial.printf("  feat_cantx_kombi2    = %s  Kombi2 0x420 temp TX\n",                     yn(cfg.feat_cantx_kombi2));
    Serial.printf("  feat_ambient_temp    = %s  T_AUS (Motor3) as outside temp in Kombi2\n", yn(cfg.feat_ambient_temp));
    cliPrintln("── CAN RX frames (disable if frame absent on your ECU) ──");
    Serial.printf("  feat_can_rpm         = %s  parse 0x280 Motor1  — RPM + load\n",         yn(cfg.feat_can_rpm));
    Serial.printf("  feat_can_temps       = %s  parse 0x288 Motor2  — coolant temp only\n",   yn(cfg.feat_can_temps));
    Serial.printf("  feat_can_boost       = %s  parse 0x290         — MAP / boost kPa\n",    yn(cfg.feat_can_boost));
    Serial.printf("  feat_can_torque      = %s  parse 0x480/0x488   — torque, MIL, cruise, glow plug\n", yn(cfg.feat_can_torque));
    Serial.printf("  feat_can_preheat     = %s  parse 0x380 Motor3  — VGL_B preheat + T_AUS outside temp\n", yn(cfg.feat_can_preheat));
    cliPrintln("── NeoPixel indicator LEDs (GPIO 4, WS2812B strip) ──────");
    Serial.printf("  feat_neopixel        = %s  NeoPixel strip enable\n", yn(cfg.feat_neopixel));
    cliPrintln("  Pixel indices / brightness: see  cal  command");
    cliPrintln("  L293D cluster outputs: see  out  command");

    cliPrintln("");
    cliPrintln("Cascade rules:");
    cliPrintln("  feat_vss=false              → feat_cantx_kombi1 forced off");
    cliPrintln("  feat_oil_lt+feat_ambient=false → feat_cantx_kombi2 forced off");
    cliPrintln("  all feat_can_* + both cantx = off → TWAI not started");
    cliPrintln("");
    cliPrintln("Usage:  feat <name> <1|0>   e.g.  feat feat_neopixel 1");
    cliPrintln("        Then reboot:               reboot");
}

static void cmdFeatSet(const char* field, const char* valStr) {
    bool val = (atoi(valStr) != 0);

    if (xSemaphoreTake(calMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        cliPrintln("  ERROR: mutex timeout");
        return;
    }

    bool found = true;
    if      (strcmp(field, "feat_vss")          == 0) calCfg.feat_vss          = val;
    else if (strcmp(field, "feat_oil_lt")       == 0) calCfg.feat_oil_lt       = val;
    else if (strcmp(field, "feat_egt")          == 0) calCfg.feat_egt          = val;
    else if (strcmp(field, "feat_cantx_kombi1") == 0) calCfg.feat_cantx_kombi1 = val;
    else if (strcmp(field, "feat_cantx_kombi2") == 0) calCfg.feat_cantx_kombi2 = val;
    else if (strcmp(field, "feat_ambient_temp") == 0) calCfg.feat_ambient_temp = val;
    else if (strcmp(field, "feat_can_rpm")      == 0) calCfg.feat_can_rpm      = val;
    else if (strcmp(field, "feat_can_temps")    == 0) calCfg.feat_can_temps    = val;
    else if (strcmp(field, "feat_can_boost")    == 0) calCfg.feat_can_boost    = val;
    else if (strcmp(field, "feat_can_torque")   == 0) calCfg.feat_can_torque   = val;
    else if (strcmp(field, "feat_can_preheat")  == 0) calCfg.feat_can_preheat  = val;
    else if (strcmp(field, "feat_neopixel")     == 0) calCfg.feat_neopixel     = val;
    else { found = false; }

    xSemaphoreGive(calMutex);

    if (!found) {
        Serial.printf("  ERROR: unknown flag '%s' — type 'feat' to list\n", field);
        return;
    }

    nvsSave();
    Serial.printf("  OK: %s = %s (saved — reboot to apply)\n",
                  field, val ? "ON" : "off");
    cliPrintln("  Type 'reboot' to restart now, or power cycle.");
}

static void cmdDisp() {
    CalConfig c = nvsSnapshot();
    cliPrintln("");
    cliPrintln("── OLED 1 — GPIO 21/22 ─────────────────────────────");
    Serial.printf("  s1_layout      = %u  (%s)\n",  c.s1_layout, layoutName(c.s1_layout));
    Serial.printf("  s1a            = %u  (%s)  primary\n",   c.s1a, sensorName(c.s1a));
    Serial.printf("  s1b            = %u  (%s)  secondary\n", c.s1b, sensorName(c.s1b));
    Serial.printf("  s1c            = %u  (%s)  tertiary (TRIPLE panel C / WIDE alt)\n", c.s1c, sensorName(c.s1c));
    Serial.printf("  s1_wide_right  = %u  (WIDE: big panel on %s)\n",
                  (unsigned)c.s1_wide_right, c.s1_wide_right ? "RIGHT" : "LEFT");
    cliPrintln("── OLED 2 — GPIO 26/27 ─────────────────────────────");
    Serial.printf("  s2_layout      = %u  (%s)\n",  c.s2_layout, layoutName(c.s2_layout));
    Serial.printf("  s2a            = %u  (%s)  primary\n",   c.s2a, sensorName(c.s2a));
    Serial.printf("  s2b            = %u  (%s)  secondary\n", c.s2b, sensorName(c.s2b));
    Serial.printf("  s2c            = %u  (%s)  tertiary\n",  c.s2c, sensorName(c.s2c));
    Serial.printf("  s2_wide_right  = %u  (WIDE: big panel on %s)\n",
                  (unsigned)c.s2_wide_right, c.s2_wide_right ? "RIGHT" : "LEFT");
    cliPrintln("── Display options ─────────────────────────────────");
    Serial.printf("  show_bar       = %u  (threshold bar %s)\n",
                  (unsigned)c.show_bar,    c.show_bar    ? "ON"  : "off");
    Serial.printf("  boost_bar      = %u  (boost in %s)\n",
                  (unsigned)c.boost_bar,   c.boost_bar   ? "bar" : "PSI");
    Serial.printf("  oilprs_psi     = %u  (oil pressure in %s)\n",
                  (unsigned)c.oilprs_psi,  c.oilprs_psi  ? "PSI" : "bar");
    cliPrintln("── Sensor IDs ──────────────────────────────────────");
    cliPrintln("  0=EGT  1=OILT  2=BST  3=IAT  4=RPM  5=TRQ  6=OIL%  7=OILP");
    cliPrintln("── Layout modes ────────────────────────────────────");
    cliPrintln("  0=DOUBLE  1=SINGLE  2=WIDE  3=TRIPLE");
    cliPrintln("");
    cliPrintln("Changes take effect immediately — no reboot needed.");
    cliPrintln("Usage:  disp <field> <value>   e.g.  disp s1_layout 2");
}

static void cmdDispSet(const char* field, const char* valStr) {
    int   ival = atoi(valStr);
    bool  bval = (ival != 0);

    // Validate sensor ID fields
    auto isSensor = [](int v) { return v >= 0 && v < SENS_COUNT; };
    auto isLayout = [](int v) { return v >= 0 && v <= LAYOUT_TRIPLE; };

    if (xSemaphoreTake(calMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        cliPrintln("  ERROR: mutex timeout");
        return;
    }

    bool found = true;
    bool badVal = false;

    if      (strcmp(field, "s1_layout")     == 0) { if (isLayout(ival)) calCfg.s1_layout = (uint8_t)ival; else badVal = true; }
    else if (strcmp(field, "s2_layout")     == 0) { if (isLayout(ival)) calCfg.s2_layout = (uint8_t)ival; else badVal = true; }
    else if (strcmp(field, "s1a")           == 0) { if (isSensor(ival)) calCfg.s1a       = (uint8_t)ival; else badVal = true; }
    else if (strcmp(field, "s1b")           == 0) { if (isSensor(ival)) calCfg.s1b       = (uint8_t)ival; else badVal = true; }
    else if (strcmp(field, "s1c")           == 0) { if (isSensor(ival)) calCfg.s1c       = (uint8_t)ival; else badVal = true; }
    else if (strcmp(field, "s2a")           == 0) { if (isSensor(ival)) calCfg.s2a       = (uint8_t)ival; else badVal = true; }
    else if (strcmp(field, "s2b")           == 0) { if (isSensor(ival)) calCfg.s2b       = (uint8_t)ival; else badVal = true; }
    else if (strcmp(field, "s2c")           == 0) { if (isSensor(ival)) calCfg.s2c       = (uint8_t)ival; else badVal = true; }
    else if (strcmp(field, "s1_wide_right") == 0) calCfg.s1_wide_right = bval;
    else if (strcmp(field, "s2_wide_right") == 0) calCfg.s2_wide_right = bval;
    else if (strcmp(field, "show_bar")      == 0) calCfg.show_bar      = bval;
    else if (strcmp(field, "boost_bar")     == 0) calCfg.boost_bar     = bval;
    else if (strcmp(field, "oilprs_psi")    == 0) calCfg.oilprs_psi    = bval;
    else { found = false; }

    xSemaphoreGive(calMutex);

    if (!found) {
        Serial.printf("  ERROR: unknown field '%s' — type 'disp' to list\n", field);
        return;
    }
    if (badVal) {
        if (strcmp(field+1, "1_layout") == 0 || strcmp(field+1, "2_layout") == 0)
            cliPrintln("  ERROR: layout must be 0-3  (0=DOUBLE 1=SINGLE 2=WIDE 3=TRIPLE)");
        else
            Serial.printf("  ERROR: sensor ID must be 0-%d\n", SENS_COUNT - 1);
        return;
    }

    nvsSave();
    Serial.printf("  OK: %s = %s  (saved — live on next frame)\n", field, valStr);
}

// ── Simulation commands ───────────────────────────────────────

static void cmdSim() {
    cliPrintln("");
    Serial.printf("  Simulation mode: %s\n", g_sim_active ? "ON" : "off");
    if (!g_sim_active) {
        cliPrintln("  Hardware active. Use 'sim on' or 'sim demo' to enable.");
        cliPrintln("  sim set <field> <value> works regardless of sim state.");
        return;
    }
    DashData d = {};
    if (xSemaphoreTake(simMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        d = g_sim_data;
        xSemaphoreGive(simMutex);
    }
    cliPrintln("── CAN fields (injected) ───────────────────────────");
    Serial.printf("  rpm        = %u\n",     d.rpm);
    Serial.printf("  coolant    = %u °C\n",  d.coolant_temp_c);
    Serial.printf("  iat        = %d °C\n",  (int)d.iat_c);
    Serial.printf("  boost      = %u kPa\n", d.map_kpa);
    Serial.printf("  mil        = %s\n",     d.mil_on    ? "ON" : "off");
    Serial.printf("  cruise     = %s\n",     d.cruise_on ? "ON" : "off");
    Serial.printf("  trq_a      = %u  (%.0f Nm)\n", d.torque_actual, d.torque_actual_nm);
    Serial.printf("  trq_d      = %u\n",     d.torque_demand);
    Serial.printf("  trq_nm     = %u Nm  (engine max)\n", d.torque_max_nm);
    cliPrintln("── Sensor fields (injected) ────────────────────────");
    Serial.printf("  oilp       = %.1f PSI\n", d.oil_pressure_psi);
    Serial.printf("  egt        = %.1f °C\n",  d.egt_celsius);
    Serial.printf("  speed      = %u km/h\n",  d.vss_kmh);
    if (d.oil_temp_c == 0) cliPrintln("  oilt       = ---  (0 = signal lost)");
    else Serial.printf("  oilt       = %d °C\n", (int)d.oil_temp_c - 40);
    Serial.printf("  oillvl     = %u %%\n",    d.oil_level);
    Serial.printf("  can_err    = 0x%02X\n",   d.can_error_flags);
    cliPrintln("");
    cliPrintln("Usage:  sim set <field> <value>   e.g.  sim set rpm 2500");
    cliPrintln("        sim off   — resume hardware");
    cliPrintln("        sim demo  — reload running-engine scenario");
}

static void cmdSimSet(const char* field, const char* valStr) {
    float fval = atof(valStr);
    int   ival = atoi(valStr);

    if (xSemaphoreTake(simMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        cliPrintln("  ERROR: mutex timeout");
        return;
    }

    bool found = true;
    if      (strcmp(field, "rpm")     == 0) g_sim_data.rpm              = (uint16_t)ival;
    else if (strcmp(field, "coolant") == 0) g_sim_data.coolant_temp_c   = (uint8_t)ival;
    else if (strcmp(field, "iat")     == 0) g_sim_data.iat_c            = (int8_t)ival;
    else if (strcmp(field, "boost")   == 0) g_sim_data.map_kpa          = (uint16_t)ival;
    else if (strcmp(field, "mil")     == 0) g_sim_data.mil_on           = (ival != 0);
    else if (strcmp(field, "cruise")  == 0) g_sim_data.cruise_on        = (ival != 0);
    else if (strcmp(field, "trq_a")   == 0) {
        g_sim_data.torque_actual    = (uint8_t)ival;
        g_sim_data.torque_actual_nm = (ival / 255.0f) * g_sim_data.torque_max_nm;
    }
    else if (strcmp(field, "trq_d")   == 0) g_sim_data.torque_demand    = (uint8_t)ival;
    else if (strcmp(field, "trq_nm")  == 0) {
        g_sim_data.torque_max_nm    = (uint16_t)ival;
        g_sim_data.torque_actual_nm = (g_sim_data.torque_actual / 255.0f) * (uint16_t)ival;
    }
    else if (strcmp(field, "oilp")    == 0) g_sim_data.oil_pressure_psi = fval;
    else if (strcmp(field, "egt")     == 0) g_sim_data.egt_celsius      = fval;
    else if (strcmp(field, "speed")   == 0) g_sim_data.vss_kmh          = (uint16_t)ival;
    else if (strcmp(field, "oilt")    == 0) g_sim_data.oil_temp_c       = (uint8_t)(ival + 40);
    else if (strcmp(field, "oillvl")  == 0) g_sim_data.oil_level        = (uint8_t)ival;
    else if (strcmp(field, "can_err") == 0) g_sim_data.can_error_flags  = (uint8_t)ival;
    else { found = false; }

    xSemaphoreGive(simMutex);

    if (!found) {
        Serial.printf("  ERROR: unknown field '%s'\n", field);
        cliPrintln("  CAN:    rpm coolant iat boost mil cruise trq_a trq_d trq_nm");
        cliPrintln("  Sensor: oilp egt speed oilt oillvl can_err");
        return;
    }
    Serial.printf("  OK: sim.%s = %s\n", field, valStr);
}

static void cmdSimDemo() {
    if (xSemaphoreTake(simMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        cliPrintln("  ERROR: mutex timeout");
        return;
    }
    g_sim_data                  = {};
    g_sim_data.rpm              = 1500;
    g_sim_data.coolant_temp_c   = 90;
    g_sim_data.iat_c            = 28;
    g_sim_data.map_kpa          = 125;
    g_sim_data.mil_on           = false;
    g_sim_data.cruise_on        = false;
    g_sim_data.torque_max_nm    = 255;
    g_sim_data.torque_actual    = 80;
    g_sim_data.torque_actual_nm = (80.0f / 255.0f) * 255.0f;
    g_sim_data.torque_demand    = 60;
    g_sim_data.oil_pressure_psi = 44.5f;
    g_sim_data.egt_celsius      = 380.0f;
    g_sim_data.vss_kmh          = 0;
    g_sim_data.oil_temp_c       = 130;   // 90°C display (130-40=90)
    g_sim_data.oil_level        = 82;
    g_sim_data.can_error_flags  = 0x00;
    xSemaphoreGive(simMutex);

    g_sim_active = true;
    cliPrintln("  Demo scenario loaded — sim ON:");
    cliPrintln("    RPM 1500 | Coolant 90°C | EGT 380°C");
    cliPrintln("    Oil 44.5 PSI | Oil temp 90°C | Oil level 82%");
    cliPrintln("    Boost 125 kPa | IAT 28°C | MIL off | Cruise off");
    cliPrintln("  Type 'show' to verify.  'sim set <f> <v>' to adjust.");
    cliPrintln("  Type 'sim off' to resume hardware.");
}

// ── Out command — L293D channel assignment ────────────────────
static const char* chFuncName(uint8_t fn) {
    switch (fn) {
    case 0: return "none";
    case 1: return "coolant";
    case 2: return "oil_press";
    case 3: return "mil";
    case 4: return "cruise";
    case 5: return "glow";
    case 6: return "preheat";
    case 7: return "oil_level";
    case 8: return "boost";
    default: return "?";
    }
}

static void cmdOut() {
    CalConfig cfg = nvsSnapshot();
    cliPrintln("");
    cliPrintln("── L293D Output Channels ───────────────────────────");
    Serial.printf("  ch1 (GPIO 33) = %u  %s\n", cfg.ch1_func, chFuncName(cfg.ch1_func));
    Serial.printf("  ch2 (GPIO 32) = %u  %s\n", cfg.ch2_func, chFuncName(cfg.ch2_func));
    Serial.printf("  ch3 (GPIO 14) = %u  %s\n", cfg.ch3_func, chFuncName(cfg.ch3_func));
    Serial.printf("  ch4 (GPIO 13) = %u  %s\n", cfg.ch4_func, chFuncName(cfg.ch4_func));
    cliPrintln("── Function IDs ────────────────────────────────────");
    cliPrintln("  0=none      1=coolant    2=oil_press  3=mil");
    cliPrintln("  4=cruise    5=glow       6=preheat    7=oil_level  8=boost");
    cliPrintln("");
    cliPrintln("Changes take effect immediately — no reboot needed.");
    cliPrintln("Usage:  out ch<1-4> <0-8>   e.g.  out ch3 5");
}

static void cmdOutSet(const char* channel, const char* valStr) {
    int fn = atoi(valStr);
    if (fn < 0 || fn >= CH_FUNC_COUNT) {
        Serial.printf("  ERROR: func id %d out of range (0-%d)\n", fn, CH_FUNC_COUNT - 1);
        return;
    }

    if (xSemaphoreTake(calMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        cliPrintln("  ERROR: mutex timeout");
        return;
    }

    bool found = true;
    if      (strcmp(channel, "ch1") == 0) calCfg.ch1_func = (uint8_t)fn;
    else if (strcmp(channel, "ch2") == 0) calCfg.ch2_func = (uint8_t)fn;
    else if (strcmp(channel, "ch3") == 0) calCfg.ch3_func = (uint8_t)fn;
    else if (strcmp(channel, "ch4") == 0) calCfg.ch4_func = (uint8_t)fn;
    else { found = false; }

    xSemaphoreGive(calMutex);

    if (!found) {
        Serial.printf("  ERROR: unknown channel '%s' — use ch1 ch2 ch3 ch4\n", channel);
        return;
    }

    nvsSave();
    Serial.printf("  OK: %s → %s (%d) — active next cycle\n",
                  channel, chFuncName((uint8_t)fn), fn);
}

// ── Neo command — NeoPixel pixel function assignment ──────────
static const char* neoFuncName(uint8_t fn) {
    switch (fn) {
    case NEO_FUNC_NONE:    return "none";
    case NEO_FUNC_MIL:     return "mil";
    case NEO_FUNC_CRUISE:  return "cruise";
    case NEO_FUNC_GLOW:    return "glow";
    case NEO_FUNC_PREHEAT: return "preheat";
    case NEO_FUNC_COOLANT: return "coolant";
    case NEO_FUNC_OIL_LOW: return "oil_low";
    case NEO_FUNC_CAN_ERR: return "can_err";
    default:               return "?";
    }
}

static void cmdNeo() {
    CalConfig cfg = nvsSnapshot();
    cliPrintln("");
    cliPrintln("── NeoPixel pixel function assignments ─────────────");
    uint8_t n = cfg.neopixel_count < NEO_MAX_PIXELS ? cfg.neopixel_count : NEO_MAX_PIXELS;
    for (uint8_t i = 0; i < n; i++) {
        Serial.printf("  px%u = %u  %s\n", i, cfg.neo_px_func[i],
                      neoFuncName(cfg.neo_px_func[i]));
    }
    cliPrintln("── Function IDs ────────────────────────────────────");
    cliPrintln("  0=none    1=mil     2=cruise  3=glow");
    cliPrintln("  4=preheat 5=coolant 6=oil_low 7=can_err");
    cliPrintln("── MIL blink patterns ──────────────────────────────");
    cliPrintln("  mil_type 1 (Engine)    — triple pulse RED   (3×120ms, 700ms pause)");
    cliPrintln("  mil_type 2 (Emissions) — slow blink ORANGE  (500ms on/off)");
    cliPrintln("  mil_type 3 (Too Fast)  — double pulse YELLOW (2×150ms, 600ms pause)");
    cliPrintln("  oil_low / coolant      — slow blink RED (fallback)");
    cliPrintln("");
    cliPrintln("Changes take effect immediately — no reboot needed.");
    cliPrintln("Usage:  neo px<0-7> <0-7>   e.g.  neo px0 1");
}

static void cmdNeoSet(const char* pixel, const char* valStr) {
    if (pixel[0] != 'p' || pixel[1] != 'x' || !isdigit((unsigned char)pixel[2])) {
        Serial.printf("  ERROR: unknown pixel '%s' — use px0..px%d\n",
                      pixel, NEO_MAX_PIXELS - 1);
        return;
    }
    int idx = atoi(pixel + 2);
    if (idx < 0 || idx >= NEO_MAX_PIXELS) {
        Serial.printf("  ERROR: pixel index %d out of range (0-%d)\n",
                      idx, NEO_MAX_PIXELS - 1);
        return;
    }
    int fn = atoi(valStr);
    if (fn < 0 || fn >= NEO_FUNC_COUNT) {
        Serial.printf("  ERROR: func id %d out of range (0-%d)\n",
                      fn, NEO_FUNC_COUNT - 1);
        return;
    }

    if (xSemaphoreTake(calMutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        cliPrintln("  ERROR: mutex timeout");
        return;
    }
    calCfg.neo_px_func[idx] = (uint8_t)fn;
    xSemaphoreGive(calMutex);

    nvsSave();
    Serial.printf("  OK: px%d → %s (%d) — active next cycle\n",
                  idx, neoFuncName((uint8_t)fn), fn);
}

static void cmdTasks() {
    cliPrintln("");
    cliPrintln("── FreeRTOS tasks ──────────────────────────────────");
    Serial.printf("  %-16s %-6s %-6s\n", "Name", "Prio", "HWM");
    Serial.printf("  %-16s %-6s %-6s\n", "────────────────","──────","──────");

    // Iterate WDT-subscribed tasks (all tasks that called wdtSubscribe)
    for (int i = 0; i < _wdtCount; i++) {
        if (_wdtHandles[i] == nullptr) continue;
        Serial.printf("  %-16s %-6u %-6u\n",
                      pcTaskGetName(_wdtHandles[i]),
                      (unsigned)uxTaskPriorityGet(_wdtHandles[i]),
                      (unsigned)uxTaskGetStackHighWaterMark(_wdtHandles[i]));
    }
    Serial.printf("\n  Free heap: %u bytes\n", esp_get_free_heap_size());
}

// ── ADC input channels ────────────────────────────────────────
static const char* adcFuncName(uint8_t f) {
    switch (f) {
    case ADC_FUNC_OIL_PRESS:  return "OIL_PRESS";
    case ADC_FUNC_BOOST:      return "BOOST";
    case ADC_FUNC_FUEL_PRESS: return "FUEL_PRESS";
    case ADC_FUNC_FUEL_LEVEL: return "FUEL_LEVEL";
    default:                   return "NONE";
    }
}

static bool isValidADC1Pin(uint8_t pin) {
    return pin == 32 || pin == 33 || pin == 34 ||
           pin == 35 || pin == 36 || pin == 39;
}

static void cmdAdc() {
    CalConfig cfg = nvsSnapshot();
    cliPrintln("");
    cliPrintln("── ADC Input Channels ──────────────────────────────────────────");
    cliPrintln("  ch  GPIO  Function     min       max      state");
    for (int i = 0; i < ADC_CH_COUNT; i++) {
        Serial.printf("  %d   %-4u  %-11s  %7.1f   %7.1f  [%s]\n",
            i, cfg.adc_pin[i], adcFuncName(cfg.adc_func[i]),
            cfg.adc_min[i], cfg.adc_max[i],
            cfg.feat_adc[i] ? "on" : "off");
    }
    cliPrintln("");
    cliPrintln("  Valid ADC1 GPIOs: 32 33 34 35 36 39");
    cliPrintln("  Functions:  0=NONE  1=OIL_PRESS  2=BOOST  3=FUEL_PRESS  4=FUEL_LEVEL");
    cliPrintln("  Usage: adc ch<0-3> on|off|pin <g>|func <f>|min <v>|max <v>");
}

static void cmdAdcSet(const char* ch, const char* sub, const char* val) {
    if (!ch || ch[0] != 'c' || ch[1] != 'h' || !isdigit((unsigned char)ch[2])) {
        cliPrintln("  ERROR: invalid channel — use ch0..ch3");
        return;
    }
    int idx = atoi(ch + 2);
    if (idx < 0 || idx >= ADC_CH_COUNT) {
        Serial.printf("  ERROR: channel %d out of range (0-%d)\n", idx, ADC_CH_COUNT - 1);
        return;
    }
    if (!sub) { cliPrintln("  ERROR: missing subcommand (on|off|pin|func|min|max)"); return; }

    bool needVal = !(strcmp(sub, "on") == 0 || strcmp(sub, "off") == 0);
    if (needVal && !val) { cliPrintln("  ERROR: missing value"); return; }

    if (xSemaphoreTake(calMutex, pdMS_TO_TICKS(100)) != pdTRUE) {
        cliPrintln("  ERROR: mutex timeout");
        return;
    }

    bool ok = true;
    if (strcmp(sub, "on") == 0) {
        calCfg.feat_adc[idx] = true;
    } else if (strcmp(sub, "off") == 0) {
        calCfg.feat_adc[idx] = false;
    } else if (strcmp(sub, "pin") == 0) {
        int pin = atoi(val);
        if (!isValidADC1Pin((uint8_t)pin)) {
            xSemaphoreGive(calMutex);
            Serial.printf("  ERROR: GPIO %d not valid ADC1 (use 32 33 34 35 36 39)\n", pin);
            return;
        }
        calCfg.adc_pin[idx] = (uint8_t)pin;
    } else if (strcmp(sub, "func") == 0) {
        int fn = atoi(val);
        if (fn < 0 || fn >= ADC_FUNC_COUNT) {
            xSemaphoreGive(calMutex);
            Serial.printf("  ERROR: func %d out of range (0-%d)\n", fn, ADC_FUNC_COUNT - 1);
            return;
        }
        calCfg.adc_func[idx] = (uint8_t)fn;
    } else if (strcmp(sub, "min") == 0) {
        calCfg.adc_min[idx] = atof(val);
    } else if (strcmp(sub, "max") == 0) {
        calCfg.adc_max[idx] = atof(val);
    } else {
        ok = false;
    }

    xSemaphoreGive(calMutex);
    if (!ok) { Serial.printf("  ERROR: unknown subcommand '%s'\n", sub); return; }
    nvsSave();
    Serial.printf("  ADC ch%d %s → saved\n", idx, sub);
}

// ── Command dispatcher ────────────────────────────────────────
static void dispatch(char* line) {
    // Tokenise — first word is command, rest are args
    char* cmd  = strtok(line, " \t");
    char* arg1 = strtok(nullptr, " \t");
    char* arg2 = strtok(nullptr, " \t");
    char* arg3 = strtok(nullptr, " \t");

    if (!cmd || cmd[0] == '\0') return;

    if      (strcmp(cmd, "help")  == 0) cmdHelp();
    else if (strcmp(cmd, "show")  == 0) cmdShow();
    else if (strcmp(cmd, "cal")   == 0) {
        if (arg1 && arg2) cmdCalSet(arg1, arg2);
        else              cmdCal();
    }
    else if (strcmp(cmd, "reset") == 0) cmdReset();
    else if (strcmp(cmd, "crash") == 0) cmdCrash();
    else if (strcmp(cmd, "tasks") == 0) cmdTasks();
    else if (strcmp(cmd, "disp")  == 0) {
        if (arg1 && arg2) cmdDispSet(arg1, arg2);
        else              cmdDisp();
    }
    else if (strcmp(cmd, "feat")  == 0) {
        if (arg1 && arg2) cmdFeatSet(arg1, arg2);
        else              cmdFeat();
    }
    else if (strcmp(cmd, "out") == 0) {
        if (arg1 && arg2) cmdOutSet(arg1, arg2);
        else              cmdOut();
    }
    else if (strcmp(cmd, "neo") == 0) {
        if (arg1 && arg2) cmdNeoSet(arg1, arg2);
        else              cmdNeo();
    }
    else if (strcmp(cmd, "adc") == 0) {
        if (arg1) cmdAdcSet(arg1, arg2, arg3);
        else      cmdAdc();
    }
    else if (strcmp(cmd, "sim") == 0) {
        if (!arg1) {
            cmdSim();
        } else if (strcmp(arg1, "on") == 0) {
            g_sim_active = true;
            cliPrintln("  Sim ON — hardware bypassed. Type 'sim' to inspect/set values.");
        } else if (strcmp(arg1, "off") == 0) {
            g_sim_active = false;
            cliPrintln("  Sim OFF — hardware resumed.");
        } else if (strcmp(arg1, "demo") == 0) {
            cmdSimDemo();
        } else if (strcmp(arg1, "set") == 0) {
            char* arg3 = strtok(nullptr, " \t");
            if (arg2 && arg3) cmdSimSet(arg2, arg3);
            else cliPrintln("  Usage: sim set <field> <value>   e.g.  sim set rpm 2500");
        } else {
            Serial.printf("  Unknown sim subcommand '%s'\n", arg1);
            cliPrintln("  Usage: sim | sim on | sim off | sim demo | sim set <f> <v>");
        }
    }
    else if (strcmp(cmd, "reboot") == 0) {
        cliPrintln("  Rebooting...");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    }
    else {
        Serial.printf("  Unknown command '%s' — type 'help'\n", cmd);
    }
}

// ── Task ─────────────────────────────────────────────────────
void taskCLI(void* pvParameters) {
    simMutex = xSemaphoreCreateMutex();

    Serial.println("[CLI] Task started on core " +
                   String(xPortGetCoreID()));
    Serial.println("[CLI] Type 'help' for commands");
    prompt();

    for (;;) {
        // Read available serial bytes into line buffer
        while (Serial.available()) {
            char c = (char)Serial.read();

            if (c == '\r') continue;   // ignore CR in CRLF pairs

            if (c == '\n') {
                // Execute line
                Serial.println();      // echo newline
                buf[bufPos] = '\0';
                if (bufPos > 0) dispatch(buf);
                bufPos = 0;
                prompt();

            } else if (c == 127 || c == '\b') {
                // Backspace
                if (bufPos > 0) {
                    bufPos--;
                    Serial.print("\b \b");  // erase character on terminal
                }

            } else if (bufPos < CLI_BUF_LEN - 1) {
                // Normal character — echo and store
                Serial.print(c);
                buf[bufPos++] = c;
            }
        }

        // Yield — CLI runs at lowest priority, never starves other tasks
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
