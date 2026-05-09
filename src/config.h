#pragma once
// ============================================================
//  config.h — All pins, CAN IDs, and calibration constants
//  Board: ESP32 DOIT DevKit V1 (30-pin)
//
//  STRAPPING PINS — do not drive at boot:
//    GPIO  0 — boot mode    (LOW = flash mode)
//    GPIO  2 — onboard LED  (must be LOW at boot)
//    GPIO  5 — VSPI CS      (must be HIGH at boot)
//    GPIO 12 — flash voltage (must be LOW at boot)
//    GPIO 15 — UART log     (must be HIGH at boot)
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

// Motor2 0x288 — coolant temp only (20ms)
//   VAG xcdUMRT encoding: raw = (°C × 0.75) + 48  →  °C = (raw − 48) / 0.75
//   Byte 2 = status flags (S_GRA/S_OBDII/S_NB/etc.) — NOT temperature
#define CAN_ID_TEMPS            0x288
#define CAN_BYTE_COOLANT        1       // T_WTF_MO2: coolant temp (VAG encoded)

// MAP / boost 0x290 (20ms)
#define CAN_ID_BOOST            0x290
#define CAN_BYTE_MAP            2       // MAP raw byte; multiply by CAN_BOOST_MULTIPLIER
#define CAN_BOOST_MULTIPLIER    2       // raw × 2 = absolute kPa (verify with sniffer — some variants use 1)

// Motor3 0x380 — engine status + glow plug preheat signal
//   Byte 0 bit 0: VGL_B (Vorglühmeldung) — glow plug preheat NEEDED/active (RCOS gsmGLUEH)
//   Byte 0 bit 6: S_MSG_G — ECU locked (inverted: 1=locked)
//   Byte 1: T_AUS — outside air temperature 0–0xFE, 0xFF=sensor fault (RCOS anmLTF)
#define CAN_ID_MOTOR3           0x380
#define CAN_BYTE_PREHEAT        0
#define CAN_BIT_PREHEAT         0x01    // bit 0: VGL_B — glow plug preheat needed
#define CAN_BYTE_T_AUS          1       // T_AUS: outside air temp (VAG encoded, RCOS anmLTF)

// Motor5 MUX frame 0x480 — multiplexed engine data + status bits
#define CAN_ID_MOTOR5           0x480
// Byte 0: MUX packed field — bits[1:0] = MUX_CODE, bits[7:2] = MUX_INFO (6-bit value)
//   MUX cycles every mrwMULANZ×20ms through codes 00-11:
//   00 = mrwMDmax  : max torque / 10 [Nm]
//   01 = mrwNMDmax : RPM at max torque / 100 [min-1]
//   10 = mrwTabTyp : engine type flags
//   11 = mrwReserv : reserved
#define CAN_BYTE_MUX            0
#define CAN_MUX_CODE_MASK       0x03    // lower 2 bits = MUX code
#define CAN_MUX_INFO_SHIFT      2       // shift right 2 → 6-bit MUX info
#define CAN_MUX_COD_MAXNM       0x00    // MUX code 00 = max torque
#define CAN_MUX_MAXNM_SCALE     10      // info × 10 = Nm
// Byte 1 lamp status — present in all Motor5 frames, independent of MUX code
//   Bit 0 (0x01): S_LKL    — charge/alternator lamp
//   Bit 1 (0x02): S_LGAZ   — glow plug indicator (SYS-O pin state)
//   Bit 2 (0x04): S_LEGAS  — E-gas lamp (not processed by ECU)
//   Bit 3 (0x08): S_LOBDII — OBD-II / MIL lamp (MIL-O pin state)
//   Bit 4 (0x10): S_WCAT   — CAT warning (not processed)
//   Bit 5 (0x20): S_KLIO   — AC compressor off
//   Bit 6 (0x40): S_KFK    — map cooling status
//   Bit 7 (0x80): S_KKL    — AC compressor power reduction
#define CAN_BYTE_LAMPS          1
#define CAN_BIT_GLOWPLUG        0x02    // S_LGAZ: glow plug indicator
#define CAN_BIT_MIL_MOTOR5      0x08    // S_LOBDII: OBD-II MIL lamp
// Byte 6 status + MIL type — present when DLC >= 7
//   MIL type: upper nibble (bits 4-7)  0x0=none 0x1=Engine Failure 0x2=Emissions Failure 0x3=Too Fast
//   Cruise:   bit 2 (0x04) — cruise control active
#define CAN_BYTE_STATUS6        6
#define CAN_BIT_CRUISE_M5       0x04    // bit 2: cruise control active
#define CAN_SHIFT_MIL_TYPE      4       // shift right 4 to get MIL type nibble 0-3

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
//                          0x00 and 0xFF both trigger ECU fault — set S_UTF=1 when absent
//    byte 2 [bits 16-23]: T_UTF_ugf — unfiltered outside temp (not processed by ECU)
//                          send same value as byte 1
//    byte 3 [bits 24-31]: T_OTF_KO2 — oil temperature
//                          encoding: same formula as byte 1
//                          0x00 and 0xFF both trigger ECU fault — set S_OTF=1 when absent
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
//  Tach output — GPIO 23 via NPN level-shift → 5V square wave
// ------------------------------------------------------------
#define PIN_TACH_PWM        23          // GPIO 25 (DAC1) freed for future analog use
#define TACH_LEDC_CHANNEL   0
#define TACH_LEDC_TIMER     0
#define TACH_LEDC_RES_BITS  10          // 10-bit resolution

// ------------------------------------------------------------
//  L293D Generic Output Channels
//  4 channels — any mix of gauges (PWM) and lights (on/off).
//  Assigned per-channel via CLI:  out ch1 <func_id>
//  Changes take effect immediately and persist to NVS.
//
//  L293D inverted drive (VCC2 = 12V):
//    duty = 0         → IN=LOW  → output=GND  → load ON  / gauge max
//    duty = CH_DUTY_MAX → IN=HIGH → output=12V  → load OFF / gauge min
// ------------------------------------------------------------
#define PIN_CH1             33          // L293D in1 → out1 → cluster
#define PIN_CH2             32          // L293D in2 → out2 → cluster
#define PIN_CH3             14          // L293D in3 → out3 → cluster
#define PIN_CH4             13          // L293D in4 → out4 → cluster

#define CH1_LEDC_CHANNEL    1
#define CH2_LEDC_CHANNEL    2
#define CH3_LEDC_CHANNEL    3
#define CH4_LEDC_CHANNEL    4
#define CH_FREQ_HZ          490
#define CH_RES_BITS         10
#define CH_DUTY_MAX         1023        // (1 << CH_RES_BITS) - 1

// Channel function IDs — stored in NVS fields ch1_func .. ch4_func
// Default: CH1=coolant, CH2=oil_press, CH3=mil, CH4=cruise
#define CH_FUNC_NONE        0           // disabled — channel held off
#define CH_FUNC_COOLANT     1           // PWM gauge: coolant temp °C
#define CH_FUNC_OIL_PRESS   2           // PWM gauge: oil pressure PSI
#define CH_FUNC_MIL         3           // light: MIL warning blink (1 Hz / 4 Hz on CAN err)
#define CH_FUNC_CRUISE      4           // light: cruise control active (solid)
#define CH_FUNC_GLOW        5           // light: glow plug dash indicator (solid)
#define CH_FUNC_PREHEAT     6           // light: glow preheat needed (solid)
#define CH_FUNC_OIL_LEVEL   7           // PWM gauge: oil level %
#define CH_FUNC_BOOST       8           // PWM gauge: manifold boost pressure
#define CH_FUNC_COUNT       9           // sentinel — number of valid IDs

// ------------------------------------------------------------
//  NeoPixel LED strip — WS2812B (independent of L293D channels)
//  GPIO 4: free output, no strapping concerns.
//  Each pixel has an independently assigned function (NEO_FUNC_*).
//  Assign via CLI:  neo px<0-7> <func_id>
// ------------------------------------------------------------
#define PIN_NEOPIXEL        4
#define NEO_MAX_PIXELS      8           // max pixels in assignable pool

// Pixel function IDs — stored per-pixel in CalConfig.neo_px_func[]
#define NEO_FUNC_NONE       0           // pixel off
#define NEO_FUNC_MIL        1           // MIL — blink pattern varies by mil_type
#define NEO_FUNC_CRUISE     2           // cruise control active — green solid
#define NEO_FUNC_GLOW       3           // glow plug dash indicator — amber solid
#define NEO_FUNC_PREHEAT    4           // glow preheat needed (VGL_B) — blue solid
#define NEO_FUNC_COOLANT    5           // coolant over-temp — orange=warn, red=danger
#define NEO_FUNC_OIL_LOW    6           // oil pressure low — red 4 Hz blink
#define NEO_FUNC_CAN_ERR    7           // CAN bus error — white fast blink
#define NEO_FUNC_COUNT      8           // sentinel

// ------------------------------------------------------------
//  ADC Inputs (ADC1 only — ADC2 conflicts with WiFi)
//  Valid pins: 32, 33, 34, 35, 36, 39  (34/35/36/39 input-only)
// ------------------------------------------------------------
#define ADC_VREF                3.3f
#define ADC_MAX_COUNTS          4095    // 12-bit

// 4 generic configurable channels — pin/function/range stored in CalConfig
#define ADC_CH_COUNT            4

// Channel function IDs (CalConfig.adc_func[ch])
#define ADC_FUNC_NONE           0
#define ADC_FUNC_OIL_PRESS      1
#define ADC_FUNC_BOOST          2
#define ADC_FUNC_FUEL_PRESS     3
#define ADC_FUNC_FUEL_LEVEL     4
#define ADC_FUNC_COUNT          5   // sentinel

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
#define PRIORITY_LIGHTS     3           // NeoPixel strip
#define PRIORITY_OUTPUTS    4           // L293D channels + tach
#define PRIORITY_DISPLAY    2
#define PRIORITY_CLI        1           // lowest — diagnostic only, never starves tasks

#define STACK_CAN           4096
#define STACK_CANTX         2048
#define STACK_SENSORS       3072
#define STACK_PMM           2048        // ISR does heavy lifting, task is lightweight
#define STACK_LIGHTS        2048        // NeoPixel strip
#define STACK_OUTPUTS       3072        // L293D channels + tach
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
// task_outputs: 20ms loop   → feeds every 20ms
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
