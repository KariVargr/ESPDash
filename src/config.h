#pragma once
// ============================================================
//  config.h — All pins, CAN IDs, and calibration constants
//  Board: ESP32 DOIT DevKit V1 (30-pin)
//
//  STRAPPING PINS — do not drive at boot:
//    GPIO  0 — boot mode    (LOW = flash mode)
//    GPIO  2 — onboard LED  (must be LOW at boot)
//    GPIO  5 — VSPI CS      (must be HIGH at boot) ← was CAN TX, moved
//    GPIO 12 — flash voltage (must be LOW at boot)
//    GPIO 15 — UART log     (must be HIGH at boot) ← was cruise, moved
//
//  INPUT-ONLY pins (no internal pull-up, no output):
//    GPIO 34, 35, 36, 39
// ============================================================

// ------------------------------------------------------------
//  CAN Bus — TJA1051
//  TX moved from GPIO 5 (strapping) to GPIO 17 (safe output)
// ------------------------------------------------------------
#define PIN_CAN_TX          17
#define PIN_CAN_RX          16
#define CAN_BAUD_RATE       500000      // EDC15P+ runs at 500 kbps

// ------------------------------------------------------------
//  EDC15P+ CAN frames RECEIVED from ECU
//  Source: Funktionsbeschreibung EDC15+ P127-PEA, Section 10
//  Verify byte positions with sniffer on your specific ECU variant
// ------------------------------------------------------------

// Motor1 0x280 — RPM + engine load (20ms)
#define CAN_ID_RPM_LOAD         0x280
#define CAN_BYTE_RPM_HI         2       // RPM word high byte  (big-endian, /4)
#define CAN_BYTE_RPM_LO         3       // RPM word low byte
#define CAN_BYTE_LOAD           4       // engine load byte

// Motor2 0x288 — coolant + IAT temps (20ms)
//   VAG xcdUMRT encoding: raw = (°C × 0.75) + 48  →  °C = (raw − 48) / 0.75
#define CAN_ID_TEMPS            0x288
#define CAN_BYTE_COOLANT        1       // coolant temp (VAG encoded)
#define CAN_BYTE_IAT            2       // intake air temp (VAG encoded)

// MAP / boost 0x290 (20ms)
#define CAN_ID_BOOST            0x290
#define CAN_BYTE_MAP            2       // MAP raw byte; multiply by CAN_BOOST_MULTIPLIER
#define CAN_BOOST_MULTIPLIER    2       // raw × 2 = absolute kPa (verify with sniffer — some variants use 1)

// MIL + cruise status 0x540
#define CAN_ID_MIL_FLAGS        0x540
#define CAN_BYTE_FLAGS          0       // status byte
#define CAN_BIT_MIL             0x01    // bit 0: MIL lamp request
#define CAN_BIT_CRUISE          0x02    // bit 1: cruise control active

// Motor5 MUX frame 0x480 — multiplexed engine data
#define CAN_ID_MOTOR5           0x480
#define CAN_BYTE_MUX_COD        0       // MUX selector byte
#define CAN_BYTE_MUX_INFO       1       // MUX payload byte
#define CAN_MUX_COD_MAXNM       0x00    // MUX_COD value for mrwMDmax (engine max torque)
#define CAN_MUX_MAXNM_SCALE     10      // MUX_INFO × 10 = Nm  (mrwMDmax / 10 sent)

// Motor6 torque frame 0x488 (20ms)
//   0xFF in either byte = conversion error / invalid reading
#define CAN_ID_MOTOR6           0x488
#define CAN_BYTE_TORQUE_DEMAND  1       // S_Mom_Getr: desired torque 0x00–0xFE
#define CAN_BYTE_TORQUE_ACTUAL  2       // I_Mom_Getr: actual  torque 0x00–0xFE
#define CAN_TORQUE_FAULT        0xFF    // sentinel — invalid, do not display

#define CAN_ID_SPEED_ECU        0x5A0   // ECU speed out — NOT parsed (we send speed TO ECU)

// Oil temp from Oil Level/Temp sensor (12V pulse device, not EDC CAN)
// — captured separately via dedicated input, see task_sensors.cpp
// Battery voltage — NOT captured from CAN (alternator fault via fboSKW2
// is an ECU-internal flag not broadcast on a standard frame we can read)

// ------------------------------------------------------------
//  CAN frames TRANSMITTED by us TO the EDC15P+
//  Source: Funktionsbeschreibung EDC15+ P127-PEA, Section 10.8.17/18
// ------------------------------------------------------------

// Kombi1 — 0x320H — vehicle speed (Section 10.8.17)
//  Repeat rate: 20–32ms (we send every 20ms)
//  V_AKT_KO1: bit address 25, 15 bits wide (spans bytes 3–4)
//    Resolution: 0.01 km/h per bit
//    Encoding:   raw = (uint16_t)(speedKMH * 100)
//                packed into bits 25–39 of the 8-byte frame
//    Error flag: 0xFF in byte 4 = sensor fault — never send this
//  Byte layout (bit 0 = LSB of byte 0):
//    byte 0 [bits  0- 7]: status flags — we send 0x00 (forward)
//    byte 1 [bits  8-15]: more status flags — 0x00
//    byte 2 [bits 16-23]: IN_TANK (7 bits) + S_TANK — 0x00
//    byte 3 [bits 24-31]: Q_V (bit24=0) + V_AKT_KO1 bits 0-6 (low 7 bits of speed)
//    byte 4 [bits 32-39]: V_AKT_KO1 bits 7-14 (high 8 bits of speed)
//    byte 5 [bits 40-47]: V_DISP low + blinker bits — 0x00
//    byte 6 [bits 48-55]: V_DISP high — 0x00
//    byte 7 [bits 56-63]: free — 0x00
#define CAN_TX_KOMBI1           0x320
#define CAN_TX_KOMBI1_MS        20

// Kombi2 — 0x420H — temperatures (Section 10.8.18)
//  Repeat rate: 200ms (we send every 200ms)
//  CORRECTED from 0x620 — document confirms 0x420H
//  Byte layout:
//    byte 0 [bits  0- 7]: status flags
//                          bit 0 = S_UTF (outside temp error: 0=ok, 1=fault)
//                          bit 1 = S_OTF (oil temp error:     0=ok, 1=fault)
//                          bit 2 = S_WTF (coolant temp error: 0=ok, 1=fault)
//                          bits 3-7: free — 0x00
//    byte 1 [bits  8-15]: T_UTF_gef — filtered outside/ambient temp
//                          encoding: raw = (uint8_t)((°C * 0.75f) + 48.0f)
//                          0x00 = not fitted,  0xFF = error
//    byte 2 [bits 16-23]: T_UTF_ugf — unfiltered outside temp (not processed by ECU)
//                          send same value as byte 1
//    byte 3 [bits 24-31]: T_OTF_KO2 — oil temperature
//                          encoding: same formula as byte 1
//                          0x00 = not fitted,  0xFF = error
//    byte 4 [bits 32-39]: T_WTF — coolant temp (optional, we send 0x00 = not fitted)
//    bytes 5-7:            Klemme_58d, Klemme_58s, free — 0x00
#define CAN_TX_KOMBI2           0x420
#define CAN_TX_KOMBI2_MS        200

// VAG temperature encoding formula (confirmed from EDC15+ doc xcdUMRT type):
//   raw byte = (tempCelsius * 0.75f) + 48.0f
//   valid range: 0x01 (≈ -62°C) to 0xFE (≈ 275°C)
//   0x00 = sensor not fitted,  0xFF = sensor fault
#define VAG_TEMP_ENCODE(degC)   ((uint8_t)((float)(degC) * 0.75f + 48.0f))
#define VAG_TEMP_NOT_FITTED     0x00
#define VAG_TEMP_ERROR          0xFF

// ------------------------------------------------------------
//  I2C Bus 0 — Wire — OLED Display 1
// ------------------------------------------------------------
#define PIN_I2C0_SDA        21
#define PIN_I2C0_SCL        22
#define OLED1_ADDRESS       0x3C
#define OLED_WIDTH          128
#define OLED_HEIGHT         32

// ------------------------------------------------------------
//  I2C Bus 1 — Wire1 — OLED Display 2
// ------------------------------------------------------------
#define PIN_I2C1_SDA        26
#define PIN_I2C1_SCL        27
#define OLED2_ADDRESS       0x3C        // same addr, different bus

// ------------------------------------------------------------
//  Splash screen — shown on both OLEDs for SPLASH_MS at boot
//  Each OLED has a top line (row 8) and a bottom line (row 20).
//  Max ~20 chars per line at textSize 1 (6px per char, 128px wide).
// ------------------------------------------------------------
#define SPLASH_MS           2000

#define SPLASH1_LINE1       "ESPDASH V1.0"
#define SPLASH1_LINE2       "Initialising"

#define SPLASH2_LINE1       "ESPDASH V1.0"
#define SPLASH2_LINE2       "Initialising"

// ------------------------------------------------------------
//  SPI Bus — MAX6675 Exhaust Gas Temp
// ------------------------------------------------------------
#define PIN_SPI_SCK         18
#define PIN_SPI_MISO        19
#define PIN_MAX6675_CS      5

// ------------------------------------------------------------
//  Outputs — Gauges
// ------------------------------------------------------------
#define PIN_TACH_PWM        25          // NPN base → 5V tach signal
#define PIN_COOLANT_GAUGE   33          // Trigger switch drive module
#define PIN_OIL_GAUGE       32          // Trigger switch drive module

// LEDC channel for tach square wave
#define TACH_LEDC_CHANNEL   0
#define TACH_LEDC_TIMER     0
#define TACH_LEDC_RES_BITS  10          // 10-bit resolution

// Tach: 3 pulses per rev confirmed for this build
// Adjust if needle reads high/low — try 2 or 4 if needed

// ------------------------------------------------------------
//  Outputs — Indicator Lights (PC817 optocoupler, active HIGH)
//  Cruise moved from GPIO 15 (strapping pin) to GPIO 13 (safe)
// ------------------------------------------------------------
#define PIN_MIL_LIGHT       14
#define PIN_CRUISE_LIGHT    13

// ------------------------------------------------------------
//  ADC Inputs (ADC1 only — ADC2 conflicts with WiFi)
// ------------------------------------------------------------
#define PIN_OIL_PRESSURE_ADC    34      // 0–5V sensor via 10k/20k divider
#define ADC_VREF                3.3f
#define ADC_MAX_COUNTS          4095    // 12-bit ADC
#define OIL_PRESSURE_MAX_PSI    100.0f  // sensor range
#define OIL_PRESSURE_MAX_VOLTS  5.0f    // sensor output at max PSI

// Voltage divider ratio: 20k / (10k + 20k) = 0.6667
// Inverse to recover original voltage from ADC reading
#define VDIV_RATIO              (20.0f / 30.0f)

// ------------------------------------------------------------
//  VSS — Vehicle Speed Sensor (4 pulses per meter)
// ------------------------------------------------------------
#define PIN_VSS_PULSE           35          // Input-only, PCNT unit 0
#define VSS_PULSES_PER_METER    4
#define VSS_CALC_INTERVAL_MS    500

// ------------------------------------------------------------
//  Oil Level/Temp Sensor — 12V pulse device
//  Signal conditioned via voltage divider + 3.3V zener clamp on GPIO 36
//  Divider: R1=10kΩ series, R2=3.9kΩ shunt → 3.25V max at 12V
//  Add 3.3V zener from GPIO 36 to GND as hard clamp (protects at 13.8V charge)
//
//  Protocol (T_Signal = 1000ms repeat):
//    Start pulse    : 10ms HIGH — frame sync
//    T1 window      : 110ms total — temperature value
//      22ms LOW (20%), then HIGH pulse, then LOW to 80% mark
//      T_Temp width encodes temp: fraction = (width_ms / 66.0)
//    T2 window      : 110ms total — oil level value
//      22ms LOW (20%), then HIGH pulse, then LOW to 80% mark
//      T_Level width encodes level: fraction = (width_ms / 66.0)
//    T3             : 68.2ms HIGH — end marker (no data)
//    Gap            : 1141.8ms LOW to next start pulse
//
//  Value mapping (calibrate against known reference):
//    Temp:  fraction 0.0–1.0 → PMM_TEMP_MIN_C  to PMM_TEMP_MAX_C
//    Level: fraction 0.0–1.0 → 0% to 100% (display as bar)
// ------------------------------------------------------------
#define PIN_PMM_SIGNAL          36          // Input-only GPIO, no pull-up

// PMM pulse timing (microseconds for precision)
#define PMM_START_MIN_US        8000        // start pulse > 8ms = valid sync
#define PMM_START_MAX_US        12000       // start pulse < 12ms
#define PMM_WINDOW_US           110000      // each data window = 110ms
#define PMM_OFFSET_US           22000       // 20% dead zone before pulse
#define PMM_USABLE_US           66000       // 80%-20% = 66ms usable range
#define PMM_T3_MIN_US           60000       // T3 end marker > 60ms
#define PMM_SIGNAL_TIMEOUT_US   1500000     // >1.5s gap = signal lost

// Temperature range — calibrate against known oil temp reference
#define PMM_TEMP_MIN_C          -40     // Oil Level/Temp sensor min °C (calibrate via CLI oil_lt_temp_min_c)
#define PMM_TEMP_MAX_C          150     // Oil Level/Temp sensor max °C (calibrate via CLI oil_lt_temp_max_c)

// Inter-task notification bit
#define PMM_NOTIFY_BIT          0x01

// ------------------------------------------------------------
//  FreeRTOS Task Priorities (higher number = higher priority)
// ------------------------------------------------------------
#define PRIORITY_CAN        5
#define PRIORITY_CANTX      5
#define PRIORITY_SENSORS    3
#define PRIORITY_PMM        6           // highest — microsecond timing critical
#define PRIORITY_LIGHTS     3
#define PRIORITY_GAUGES     4
#define PRIORITY_DISPLAY    2
#define PRIORITY_CLI        1           // lowest — diagnostic only, never starves tasks

#define STACK_CAN           4096
#define STACK_CANTX         2048
#define STACK_SENSORS       3072
#define STACK_PMM           2048        // ISR does heavy lifting, task is lightweight
#define STACK_LIGHTS        2048
#define STACK_GAUGES        3072
#define STACK_DISPLAY       8192        // larger: Adafruit GFX uses heap
#define STACK_CLI           4096        // printf + Preferences + task list

// ------------------------------------------------------------
//  Task Watchdog Timer (TWDT)
//  Each task must call esp_task_wdt_reset() within its timeout.
//  If it doesn't, TWDT logs the offending task and reboots.
//  Timeouts are generous — they catch genuine hangs, not
//  occasional slow cycles.
// ------------------------------------------------------------
#define WDT_TIMEOUT_S           5       // global TWDT window (seconds)
#define WDT_PANIC_ON_TIMEOUT    true    // reboot on hang (false = log only)

// Per-task feed intervals — each task calls wdt_reset() at this cadence.
// Must be comfortably less than WDT_TIMEOUT_S.
// task_can:     twai_receive has 20ms timeout → feeds ~every 20ms
// task_cantx:   10ms loop   → feeds every 10ms
// task_sensors: 50ms loop   → feeds every 50ms
// task_pmm:     1.5s notify timeout → feeds every ~1.5s (within 5s window)
// task_gauges:  20ms loop   → feeds every 20ms
// task_display: 50ms loop   → feeds every 50ms
// task_lights:  20ms loop   → feeds every 20ms

// ------------------------------------------------------------
//  Queue
// ------------------------------------------------------------
#define DASH_QUEUE_DEPTH    4           // max 4 unread DashData structs

// ------------------------------------------------------------
//  Debug output flags (0 = silent in production, 1 = verbose)
// ------------------------------------------------------------
#define PMM_DEBUG           0           // set to 1 to log every PMM frame decode
