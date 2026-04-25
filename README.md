# ESPDASH — CAN Dash Controller

ESP32 DevKit V1 bridging a VW/Audi EDC15P+ ECU to a Analog DashClusters (1990 Toyota Pickup)
instrument cluster. Receives engine data over CAN, drives original air-core
gauges and indicator lights, and transmits speed/temperature back to the ECU
as a Kombi (instrument cluster) replacement.

---

## Hardware BOM

| Component | Part | GPIO |
|---|---|---|
| MCU | ESP32 DOIT DevKit V1 (30-pin) | — |
| CAN transceiver | TJA1051 | TX=17, RX=4 |
| OLED 1 | 0.91" 128×32 SSD1306 I2C | SDA=21, SCL=22 |
| OLED 2 | 0.91" 128×32 SSD1306 I2C | SDA=26, SCL=27 |
| EGT sensor | MAX6675 + K-type thermocouple | SCK=18, MISO=19, CS=23 |
| Oil pressure | 0–5V transducer | ADC1 GPIO 34 (via divider) |
| VSS speed | 4PPM pulse sensor | PCNT GPIO 35 (via divider) |
| Oil level/temp | 12V pulse sensor (Oil Level/Temp) | GPIO 36 (via divider + zener) |
| Coolant gauge | Air-core + trigger switch module | PWM GPIO 32 |
| Oil pressure gauge | Air-core + trigger switch module | PWM GPIO 33 |
| Tach gauge | Air-core, 5V square wave | LEDC GPIO 25 → NPN |
| MIL light | 12V pull-to-ground | PC817 GPIO 14 |
| Cruise light | 12V pull-to-ground | PC817 GPIO 13 |

---

## Voltage Dividers

All analog/digital inputs from 12V or 5V sources must be conditioned to
3.3V before connecting to any ESP32 GPIO pin. Exceeding 3.3V will damage
the ESP32 permanently.

### Oil Pressure ADC — GPIO 34 (0–5V transducer)

```
Sensor OUT (0–5V) ──┬── 10kΩ ──── GPIO 34
                    └── 20kΩ ──── GND
```

| Condition | Sensor V | Divider out | Safe? |
|---|---|---|---|
| 0 PSI (min) | 0.0V | 0.0V | ✓ |
| 100 PSI (max) | 5.0V | 3.33V | ✓ |

Formula: Vout = 5.0 × (20 / 30) = 3.33V ✓

---

### VSS Speed Sensor — GPIO 35

Verify your VSS sensor output voltage before wiring. If it outputs 12V pulses
use the same 10k/20k divider as oil pressure. If it outputs 5V pulses use a
10k/22k divider:

```
5V pulse source:              12V pulse source:
  10kΩ series + 22kΩ shunt     10kΩ series + 20kΩ shunt
  5V × (22/32) = 3.44V          12V × (20/30) = 8.0V ← EXCEEDS 3.3V
```

**For 12V VSS:** use **10kΩ + 3.9kΩ** and add a 3.3V zener clamp:

```
VSS (12V pulse) ──── 10kΩ ──┬──── GPIO 35
                             ├──── 3.9kΩ ──── GND
                             └──── 3.3V zener (cathode to pin, anode to GND)
```

| Condition | Input V | Divider out | Zener clamps to |
|---|---|---|---|
| Signal LOW | 0V | 0V | — |
| Signal HIGH (12V) | 12V | 3.25V | 3.3V ✓ |
| Signal HIGH (13.8V charging) | 13.8V | 3.74V | 3.3V ✓ |

---

### Oil Level/Temp Sensor — GPIO 36

The Oil Level/Temp sensor outputs 12V pulses. GPIO 36 is input-only with no internal
protection. Use a resistor divider **and** a 3.3V zener hard clamp:

```
OIL_LT signal (12V) ──── 10kΩ ──┬──── GPIO 36
                                ├──── 3.9kΩ ──── GND
                                └──── 3.3V zener (cathode to pin, anode to GND)
```

| Condition | Input V | Divider out | Zener clamps to |
|---|---|---|---|
| Signal LOW | 0V | 0V | — |
| Signal HIGH (12V) | 12V | 3.25V | 3.3V ✓ |
| Signal HIGH (13.8V charging) | 13.8V | 3.74V | 3.3V ✓ |

> **Why a zener?** GPIO 36 has no internal ESD protection diode to 3.3V.
> The 3.3V zener (1N4728A or similar) is a hard clamp — even a brief 12V
> spike during cranking cannot damage the pin.

---

## Tach Level Shift (3.3V → 5V square wave)

The tach gauge expects a 5V square wave. GPIO 25 outputs 3.3V — use a
single NPN transistor to shift the level:

```
GPIO 25 ──── 1kΩ ──── NPN base  (2N2222 or BC547)
                       NPN emitter ──── GND
5V rail ──── 10kΩ ─── NPN collector ──── Tach gauge input
```

Output is 5V square wave at 50% duty. Frequency = RPM × 3 / 60.

| RPM | Output frequency |
|---|---|
| 800 (idle) | 40 Hz |
| 2000 | 100 Hz |
| 4000 | 200 Hz |
| 6000 | 300 Hz |

---

## Indicator Lights — PC817 Optocoupler

Both MIL and Cruise lights are 12V pull-to-ground circuits. The PC817
optocoupler provides full isolation between 12V and 3.3V domains:

```
GPIO 14/13 ──── 330Ω ──── PC817 LED anode
                           PC817 LED cathode ──── GND

PC817 collector ──── 12V indicator supply
PC817 emitter   ──── GND
```

GPIO HIGH → LED on → transistor conducts → indicator circuit pulls to GND → light on.

LED current = (3.3V − 1.2V Vf) / 330Ω ≈ 6.4mA — within GPIO 12mA source limit.

---

## Strapping Pins — Do Not Use

These GPIOs are sampled by the ESP32 bootrom and must not be driven by
external circuits at power-on:

| GPIO | Function | Action |
|---|---|---|
| 0 | Boot mode | Leave unconnected |
| 2 | Onboard LED / boot | Use only as status LED |
| 5 | VSPI CS0 | Do not use — CAN TX moved to GPIO 17 |
| 12 | Flash voltage | Do not use — leave unconnected |
| 15 | UART log | Do not use — Cruise moved to GPIO 13 |

---

## CAN Bus

### Frames received from EDC15P+

Byte positions are defined as named constants in [config.h](src/config.h) — adjust there if
your ECU variant uses different offsets. Each frame can be independently disabled via
`feat_can_*` flags (see Feature Flags).

| ID | `feat_can_*` flag | Content | Byte defines |
|---|---|---|---|
| 0x280 | `feat_can_rpm` | RPM + load | `CAN_BYTE_RPM_HI`=2, `CAN_BYTE_RPM_LO`=3, `CAN_BYTE_LOAD`=4 — RPM word /4 |
| 0x288 | `feat_can_temps` | Coolant + IAT | `CAN_BYTE_COOLANT`=1, `CAN_BYTE_IAT`=2 — VAG encoding: raw=(°C×0.75)+48 |
| 0x290 | `feat_can_boost` | MAP/boost kPa | `CAN_BYTE_MAP`=2 × `CAN_BOOST_MULTIPLIER`=2 — **verify with sniffer; absent on some variants** |
| 0x540 | `feat_can_mil` | MIL + cruise | `CAN_BYTE_FLAGS`=0, `CAN_BIT_MIL`=0x01, `CAN_BIT_CRUISE`=0x02 |
| 0x480 | `feat_can_torque` | Motor5 MUX — engine max torque | `CAN_BYTE_MUX_COD`=0, `CAN_BYTE_MUX_INFO`=1, COD `0x00` → INFO×10 = Nm |
| 0x488 | `feat_can_torque` | Motor6 — desired/actual torque | `CAN_BYTE_TORQUE_DEMAND`=1, `CAN_BYTE_TORQUE_ACTUAL`=2, `0xFF`=fault |

Torque scaling: actual Nm = (raw / 255) × torque_max_nm, where torque_max_nm is read
from Motor5 MUX frame at boot.

**Verify byte positions and frame presence with a CAN sniffer before first drive.**
Use SavvyCAN + ELM327 at 500 kbps. Frame IDs and byte offsets vary by ECU revision and tune.
If a frame is absent on your ECU, disable it with `feat_can_<name> 0` and reboot — the
display panel for that sensor will show `---`.

### Frames transmitted to EDC15P+

| ID | Content | Interval |
|---|---|---|
| 0x320 | Kombi1 — vehicle speed | Every 20ms |
| 0x420 | Kombi2 — oil temp + outside temp | Every 200ms |

Source: Funktionsbeschreibung EDC15+ P127-PEA, Sections 10.8.17/18.

Speed encoding: `raw = speedKMH × 100`, packed as 15-bit field at bit address 25.
Temp encoding: `raw = (°C × 0.75) + 48`, VAG xcdUMRT type.

---

## OLED Display

Two independent 0.91" 128×32 SSD1306 OLEDs. Each screen has its own layout
mode and sensor assignment, configurable live via the `disp` CLI command.
Changes take effect on the next 50ms render frame — no reboot required.

### Layout modes

Each screen can be set independently to one of four layouts:

| Mode | ID | Description |
|---|---|---|
| `DOUBLE` | 0 | Two equal 64px panels, vertical label column on each |
| `SINGLE` | 1 | One sensor fills the full 128px width |
| `WIDE` | 2 | 2:1 split — large panel (85px) + small panel (42px); choose which side is dominant |
| `TRIPLE` | 3 | Three equal panels (~42px each) with top label rows |

### Sensor IDs

| ID | Label | Source | Unit | Alert direction |
|---|---|---|---|---|
| 0 | EGT | MAX6675 SPI | °C | High = bad |
| 1 | OILT | Oil Level/Temp sensor | °C | High = bad |
| 2 | BST | MAP kPa → gauge pressure | PSI or bar | High = bad |
| 3 | IAT | CAN 0x288 | °C | High = bad |
| 4 | RPM | CAN 0x280 | RPM | High = bad |
| 5 | TRQ | CAN 0x488 (Motor6) | Nm | High = bad |
| 6 | OIL% | Oil Level/Temp sensor | % | **Low = bad** |
| 7 | OILP | Oil pressure ADC | bar or PSI | **Low = bad** |

### Alert states

Each panel evaluates its sensor independently:

| State | Appearance |
|---|---|
| Normal | White text on black |
| Warn | Black text on white (panel inverted) |
| Danger | 4 Hz blink between inverted and normal |

Sensors 6 (OIL%) and 7 (OILP) use inverted thresholds — warn and danger
trigger when the value falls **below** the threshold, not above.

### Threshold bar

When `show_bar` is enabled (default on), a 3px bar runs along the bottom
of each panel. It fills from left to right as the sensor value approaches
its maximum. Tick marks indicate the warn and danger positions.

### Default configuration

| Screen | Layout | Sensor A | Sensor B | Sensor C |
|---|---|---|---|---|
| OLED 1 (GPIO 21/22) | WIDE | RPM (big, left) | TRQ (small, right) | — |
| OLED 2 (GPIO 26/27) | TRIPLE | BST | IAT | OILT |

---

## Oil Level/Temp Sensor Pulse Protocol

The 12V Oil Level/Temp sensor outputs oil temperature and oil level as pulse-width
encoded signals on a single wire. Full cycle = 1000ms.

```
START    T1 window (110ms)    T2 window (110ms)    T3     IDLE
│10ms│        │T_Temp│              │T_Level│       │68ms│  │1142ms│
```

- **START**: 10ms HIGH pulse — frame sync
- **T1**: HIGH pulse after 22ms offset, width encodes temperature
  - Fraction = (pulse_width_ms) / 66ms → maps to oil_lt_temp_min/max_c
- **T2**: same structure, encodes oil level 0–100%
- **T3**: 68.2ms HIGH — end marker, confirms frame valid

---

## Build & Flash

```bash
cd ESPDASH
pio run --target upload
pio device monitor
```

---

## Serial CLI (115200 baud)

Connect via `pio device monitor`. Type `help` for the full command list.

| Command | Action |
|---|---|
| `show` | Live snapshot of all sensor values (oil temp shows `---` if signal is lost) |
| `cal` | List all alert thresholds with current values |
| `cal <field> <value>` | Set a threshold and save to NVS |
| `disp` | List OLED layout and sensor assignment config |
| `disp <field> <value>` | Set a display field and save to NVS (live, no reboot) |
| `feat` | List all feature flags with current state |
| `feat <flag> <0\|1>` | Enable/disable a feature and save to NVS |
| `reset` | Restore all factory defaults |
| `crash` | Print last crash/watchdog log from NVS |
| `tasks` | FreeRTOS task health — stack HWM, priority |
| `reboot` | Restart the ESP32 |

### Display config fields (`disp`)

| Field | Default | Description |
|---|---|---|
| `s1_layout` | 2 | OLED 1 layout: 0=DOUBLE 1=SINGLE 2=WIDE 3=TRIPLE |
| `s2_layout` | 3 | OLED 2 layout |
| `s1a` | 4 (RPM) | OLED 1 primary sensor ID |
| `s1b` | 5 (TRQ) | OLED 1 secondary sensor ID |
| `s1c` | 0 (EGT) | OLED 1 tertiary sensor ID (TRIPLE panel C) |
| `s2a` | 2 (BST) | OLED 2 primary sensor ID |
| `s2b` | 3 (IAT) | OLED 2 secondary sensor ID |
| `s2c` | 1 (OILT) | OLED 2 tertiary sensor ID |
| `s1_wide_right` | 0 | WIDE: 0=large panel left, 1=large panel right |
| `s2_wide_right` | 0 | WIDE: same for OLED 2 |
| `show_bar` | 1 | 1=show 3px threshold bar, 0=hide |
| `boost_bar` | 0 | 0=boost in PSI, 1=boost in bar |
| `oilprs_psi` | 0 | 0=oil pressure in bar, 1=oil pressure in PSI |

**Examples:**
```
disp s1_layout 0        # switch OLED 1 to classic DOUBLE
disp s2_layout 1        # OLED 2: full-width single sensor
disp s2a 4              # OLED 2 primary: RPM
disp s1_wide_right 1    # WIDE: flip so TRQ is the big panel
disp show_bar 0         # hide threshold bars
disp boost_bar 1        # display boost in bar instead of PSI
```

### Alert threshold fields (`cal`)

| Field | Default | Description |
|---|---|---|
| `coolant_min_c` | 40 | Coolant gauge cold peg °C |
| `coolant_max_c` | 120 | Coolant gauge hot peg °C |
| `oil_psi_max` | 100.0 | Oil gauge full-deflection PSI |
| `tach_ppr` | 3 | Tach pulses per revolution output |
| `oil_lt_temp_min_c` | -40 | Sensor fraction 0.0 maps to this °C |
| `oil_lt_temp_max_c` | 150 | Sensor fraction 1.0 maps to this °C |
| `egt_warn` | 700 | EGT warn threshold °C |
| `egt_danger` | 815 | EGT danger threshold °C |
| `oilt_warn` | 120 | Oil temp warn threshold °C |
| `oilt_danger` | 127 | Oil temp danger threshold °C |
| `boost_warn_psi` | 30 | Boost warn threshold PSI (used for bar conversion too) |
| `boost_danger_psi` | 35 | Boost danger threshold PSI |
| `iat_warn` | 50 | IAT warn threshold °C |
| `iat_danger` | 60 | IAT danger threshold °C |
| `rpm_warn` | 4200 | RPM warn threshold |
| `rpm_danger` | 4500 | RPM danger threshold |
| `trq_warn_nm` | 380 | Torque warn threshold Nm |
| `trq_danger_nm` | 420 | Torque danger threshold Nm |
| `oillvl_warn` | 20 | Oil level warn % (warn when **below** this) |
| `oillvl_danger` | 10 | Oil level danger % (danger when **below** this) |
| `oilprs_warn_psi` | 15.0 | Oil pressure warn PSI (warn when **below** this) |
| `oilprs_danger_psi` | 7.0 | Oil pressure danger PSI (danger when **below** this) |
| `oil_pressure_low_psi` | 10.0 | Low oil pressure MIL light trigger PSI |
| `coolant_high_c` | 105 | High coolant temp MIL light trigger °C |

---

## Feature Flags

Feature flags are persisted to NVS and take effect after a reboot.
Change via `feat <flag> <1|0>` then `reboot`.

### Sensor / peripheral flags

| Flag | Default | Description |
|---|---|---|
| `feat_vss` | 1 | VSS speed capture via PCNT on GPIO 35 |
| `feat_oil_lt` | 1 | Oil Level/Temp sensor pulse decode on GPIO 36 |
| `feat_egt` | 1 | MAX6675 EGT thermocouple via SPI |
| `feat_oil_pressure` | 1 | 0–5V oil pressure ADC on GPIO 34 |
| `feat_cantx_kombi1` | 1 | Transmit Kombi1 0x320 speed to ECU |
| `feat_cantx_kombi2` | 1 | Transmit Kombi2 0x420 temps to ECU |
| `feat_ambient_temp` | 1 | Use IAT as outside temp in Kombi2 |

### CAN RX frame flags

Disable individual frames that your ECU does not broadcast. The display panel for a
disabled sensor shows `---`. If all five are off **and** both TX flags are also off,
the TWAI driver is not started at all.

| Flag | Default | Frame | Description |
|---|---|---|---|
| `feat_can_rpm` | 1 | 0x280 Motor1 | RPM + engine load |
| `feat_can_temps` | 1 | 0x288 Motor2 | Coolant temp + IAT |
| `feat_can_boost` | 1 | 0x290 | MAP / boost kPa — **disable if absent on your ECU** |
| `feat_can_mil` | 1 | 0x540 | MIL lamp + cruise active flags |
| `feat_can_torque` | 1 | 0x480/0x488 | Engine max torque + actual/desired torque |

**Cascade rules — automatically enforced at runtime:**
- `feat_vss = 0` → `feat_cantx_kombi1` forced off (no speed to send)
- `feat_oil_lt = 0` AND `feat_ambient_temp = 0` → `feat_cantx_kombi2` forced off
- all `feat_can_*` = 0 AND both `feat_cantx_*` = 0 → TWAI driver not started

**Typical bring-up sequence:**
```
feat feat_cantx_kombi1 0    # disable CAN TX until VSS calibrated
feat feat_cantx_kombi2 0    # disable CAN TX until oil sensor calibrated
feat feat_can_boost 0       # disable if 0x290 absent on your ECU variant
reboot
```
Re-enable each flag once the relevant subsystem is confirmed with a sniffer.

---

## Calibration Procedure

### 1. CAN sniffer (do this first)
Connect ELM327 + SavvyCAN at 500 kbps. Confirm frame IDs 0x280, 0x288,
0x290, 0x540 match expected byte layouts. Confirm ECU accepts 0x320 Kombi1
without logging a fault (check with VCDS or similar after 10 minutes running).

### 2. Oil Level/Temp sensor
With engine at known oil temperature (use an IR thermometer on the sump):
- In `config.h` set `PMM_DEBUG 1` and reflash — each valid frame then logs:
  `[OIL_LT] T1=XXXXus → NN°C   T2=XXXXus → NN%`
- Open serial monitor, type `show` — oil temp shows `---` if signal is lost, or `NN °C` when decoding
- Adjust `oil_lt_temp_min_c` and `oil_lt_temp_max_c` via `cal` until displayed temp matches the reference
- Set `PMM_DEBUG 0` and reflash for production (silent running)

### 3. Coolant gauge
- Engine cold: note needle position, adjust `coolant_min_c` via `cal`
- Engine at operating temp with known reference: adjust `coolant_max_c`

### 4. Oil pressure gauge
- With mechanical gauge in parallel at idle and 3000 RPM
- Adjust `oil_psi_max` via `cal` if displayed reading differs from reference

### 5. Tach
- At idle, measure NPN collector frequency with multimeter in Hz mode
- Expected: RPM × 3 / 60 (e.g. 800 RPM → 40 Hz)
- If gauge reads wrong, adjust `tach_ppr` via `cal` (try 2 or 4)

### 6. OLED alert thresholds
- Use `show` to confirm sensor readings are correct before adjusting thresholds
- Use `cal <field> <value>` to tune warn/danger levels for each sensor
- Changes to thresholds are saved to NVS and take effect immediately on the display

---

## Watchdog & Crash Logging

All active tasks subscribe to a 5-second task watchdog. If any task hangs,
the watchdog fires, writes a crash log to NVS flash, then reboots. On next
boot the crash log prints automatically:

```
╔══════════════════════════════════════╗
║         CRASH LOG — LAST REBOOT       ║
╠══════════════════════════════════════╣
║  Reset reason : Task_WDT             ║
║  Hung task    : task_display         ║
║  Uptime       : 04h 23m 12s          ║
║  Free heap    : 187432 bytes         ║
╚══════════════════════════════════════╝
```

Type `crash` in the CLI to reprint it at any time.

---

## Task Architecture

```
Core 0 (data acquisition)       Core 1 (outputs + UI)
────────────────────────        ──────────────────────────
task_can     10ms  ──┐          task_gauges   20ms
task_cantx   20ms  ──┤          task_display  50ms
task_sensors 50ms  ──┼────────► task_lights   20ms
task_pmm     ISR   ──┤          task_cli      20ms (idle)
             dashDataQueue (xQueuePeek — all consumers)
```

## File Structure

```
ESPDASH/
├── platformio.ini
├── README.md
└── src/
    ├── main.cpp           Task creation, queue init, boot sequence
    ├── config.h           All pins, CAN IDs, timing constants, PMM_DEBUG flag
    ├── shared_data.h      DashData struct (8 sensors + meta), queue handle
    ├── nvs_config.h/.cpp  CalConfig (thresholds + display config) + CrashLog
    ├── task_wdt.h/.cpp    Watchdog wrapper + panic crash-save callback
    └── tasks/
        ├── task_can       TWAI RX — EDC15P+ frame parser
        ├── task_cantx     TWAI TX — Kombi1/2 speed + temp to ECU
        ├── task_sensors   MAX6675 EGT, oil pressure ADC, VSS PCNT
        ├── task_pmm       Oil Level/Temp sensor pulse decoder
        ├── task_gauges    Trigger modules (coolant/oil), tach LEDC
        ├── task_display   Dual SSD1306 OLED — 4 layouts, 8 sensors, live config
        ├── task_lights    MIL + cruise PC817 optocoupler control
        └── task_cli       Serial CLI — show/cal/disp/feat/tasks/crash/reboot
```
