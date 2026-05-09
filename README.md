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
| CAN transceiver | TJA1051 | TX=17, RX=16 |
| OLED 1 | 0.91" 128×32 SSD1306 I2C | SDA=21, SCL=22 |
| OLED 2 | 0.91" 128×32 SSD1306 I2C | SDA=26, SCL=27 |
| EGT sensor | MAX6675 + K-type thermocouple | SCK=18, MISO=19, CS=5 |
| ADC ch0 (default: oil pressure) | 0–5V transducer | ADC1 GPIO 34 (via divider) |
| ADC ch1 (default: boost) | 0–5V transducer | ADC1 GPIO 32 |
| ADC ch2/3 (unassigned) | any 0–3.3V or divided sensor | ADC1 GPIO 39 / 33 |
| VSS speed | 4PPM pulse sensor | PCNT GPIO 35 (via divider) |
| Oil level/temp | 12V pulse sensor (Oil Level/Temp) | GPIO 36 (via divider + zener) |
| Tach gauge | Air-core, 5V square wave | LEDC GPIO 23 → NPN |
| L293DN output driver | 4-channel H-bridge | CH1=GPIO33 CH2=GPIO32 CH3=GPIO14 CH4=GPIO13 |
| NeoPixel strip (optional) | WS2812B GRB 5V | GPIO 4 |
| CH1 (default: coolant gauge) | configurable — any gauge or light | GPIO 33 |
| CH2 (default: oil pressure gauge) | configurable — any gauge or light | GPIO 32 |
| CH3 (default: MIL light) | configurable — any gauge or light | GPIO 14 |
| CH4 (default: cruise light) | configurable — any gauge or light | GPIO 13 |

---

## Voltage Dividers

All analog/digital inputs from 12V or 5V sources must be conditioned to
3.3V before connecting to any ESP32 GPIO pin. Exceeding 3.3V will damage
the ESP32 permanently.

### ADC ch0 — GPIO 34 (default: oil pressure, 0–5V transducer)

GPIO 34 is the default pin for ADC ch0 (ADC_FUNC_OIL_PRESS). If your 0–5V sensor
outputs more than 3.3V it needs a resistor divider. The `adc ch0 max` value accounts
for the divider — set it to the engineering-unit value your sensor outputs at the
actual 3.3V ADC rail voltage, not at its nominal 5V max.

```
Sensor OUT (0–5V) ──┬── 10kΩ ──── GPIO 34
                    └── 20kΩ ──── GND
```

| Condition | Sensor V | Divider out | Safe? |
|---|---|---|---|
| 0 PSI (min) | 0.0V | 0.0V | ✓ |
| 100 PSI (max) | 5.0V | 3.33V | ✓ |

Formula: Vout = 5.0 × (20 / 30) = 3.33V ✓

For direct 0–3.3V sensors (GPIO 32, 33, 39): no divider needed — set `adc ch<n> max`
to the sensor's full-scale engineering value.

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

The tach gauge expects a 5V square wave. GPIO 23 outputs 3.3V — use a
single NPN transistor to shift the level:

```
GPIO 23 ──── 1kΩ ──── NPN base  (2N2222 or BC547)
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

## L293DN Output Channels

Four generic output channels driven by an L293DN H-bridge. Each channel can be
independently assigned to any gauge (PWM) or light (on/off) function via CLI —
no reflash required.

### L293DN Wiring

```
Pin 1  (EN1,2) ──── 3.3V
Pin 9  (EN3,4) ──── 3.3V
Pin 16 (VCC1)  ──── 3.3V
Pin 8  (VCC2)  ──── 12V cluster supply rail
Pins 4,5,12,13 ──── GND

Pin 2  (IN1)  ── GPIO 33 ── Pin 3  (OUT1) ── cluster
Pin 7  (IN2)  ── GPIO 32 ── Pin 6  (OUT2) ── cluster
Pin 10 (IN3)  ── GPIO 14 ── Pin 11 (OUT3) ── cluster
Pin 15 (IN4)  ── GPIO 13 ── Pin 14 (OUT4) ── cluster
```

**Inverted drive (VCC2 = 12V):**
- IN=LOW → output=GND → current flows → load ON / gauge max deflection
- IN=HIGH → output=12V → no current → load OFF / gauge min deflection
- PWM duty 0% = ON/max, 100% = OFF/min

### Channel Function IDs

| ID | Name | Type | Source |
|---|---|---|---|
| 0 | none | — | channel disabled |
| 1 | coolant | gauge (PWM) | coolant temp °C |
| 2 | oil_press | gauge (PWM) | oil pressure PSI |
| 3 | mil | light (blink) | ECU MIL + oil low + coolant high |
| 4 | cruise | light (solid) | cruise control active |
| 5 | glow | light (solid) | glow plug dash indicator |
| 6 | preheat | light (solid) | glow preheat needed |
| 7 | oil_level | gauge (PWM) | oil level % |
| 8 | boost | gauge (PWM) | manifold boost pressure |

### Assigning channels via CLI

```
out              → list current assignments
out ch1 8        → assign CH1 to boost gauge (takes effect immediately)
out ch3 5        → assign CH3 to glow light
out ch4 0        → disable CH4
```

Channel assignments persist to NVS. No reboot required.

---

## NeoPixel Indicator Strip (WS2812B)

Optional WS2812B LED strip on **GPIO 4**. Enable with `feat feat_neopixel 1` then reboot.
Each pixel is independently assigned to one indicator function — up to 8 pixels (`NEO_MAX_PIXELS`).

### Pixel Function IDs

| ID | Name | Color | Behavior |
|---|---|---|---|
| 0 | none | — | pixel off |
| 1 | mil | red / orange / yellow | MIL blink — pattern varies by `mil_type` (see below) |
| 2 | cruise | green | solid when cruise control active |
| 3 | glow | amber | solid when glow plug indicator on |
| 4 | preheat | blue | solid when glow preheat needed (VGL_B) |
| 5 | coolant | orange / red | orange = warn threshold, red = danger threshold |
| 6 | oil_low | red | 4 Hz blink when oil pressure below threshold |
| 7 | can_err | white | fast blink on CAN bus error |

### MIL Blink Patterns (`mil` function, pixel 1)

The MIL pixel blink pattern encodes the ECU fault type from Motor5 byte 6 upper nibble:

| `mil_type` | ECU fault | Pattern | Color |
|---|---|---|---|
| 1 | Engine Failure | triple pulse — 3 × 120 ms on/off, 700 ms pause | RED |
| 2 | Emissions Failure | slow blink — 500 ms on / 500 ms off | ORANGE |
| 3 | Too Fast | double pulse — 2 × 150 ms on/off, 600 ms pause | YELLOW |
| 0 / other | unknown / oil low / coolant high | slow blink — 500 ms on / 500 ms off | RED |

### Assigning pixels via CLI

```
neo              → list current pixel assignments
neo px0 1        → assign pixel 0 to MIL (takes effect immediately)
neo px1 2        → assign pixel 1 to cruise
neo px2 5        → assign pixel 2 to coolant temp indicator
neo px5 0        → disable pixel 5
```

Default assignment (8-pixel strip): `px0=mil, px1=cruise, px2=glow, px3=preheat, px4=coolant, px5=oil_low, px6-7=none`

### NeoPixel calibration (via `cal` command)

```
cal neopixel_count 6        → strip has 6 LEDs
cal neopixel_brightness 200 → set brightness 0-255
```

Alert thresholds that drive pixel color changes:

| `cal` field | Default | Effect |
|---|---|---|
| `coolant_high_c` | 105 | coolant pixel turns orange above this |
| `coolant_danger_c` | 115 | coolant pixel turns red above this |
| `oil_pressure_low_psi` | 10.0 | oil_low pixel blinks below this |

---

## ADC Input Channels

Four generic ADC1 input channels, each independently configurable for pin, function,
and engineering-unit range. All channels disabled by default — enable via `adc ch<n> on`.
No reboot required; changes take effect within the next 50ms sensor loop.

### Channel defaults

| ch | GPIO | Default function | Default range | State |
|---|---|---|---|---|
| 0 | 34 | OIL_PRESS | 0–100 PSI | off |
| 1 | 32 | BOOST | 0–35 PSI | off |
| 2 | 39 | NONE | 0–100 | off |
| 3 | 33 | NONE | 0–100 | off |

Valid ADC1 GPIO pins: **32, 33, 34, 35, 36, 39** (34/35/36/39 are input-only).
Do not use ADC2 (GPIO 0,2,4,12-15,25-27) — conflicts with WiFi even when idle.

### Function IDs

| ID | Name | DashData field written |
|---|---|---|
| 0 | NONE | — (channel skip) |
| 1 | OIL_PRESS | `oil_pressure_psi` |
| 2 | BOOST | `boost_psi` |
| 3 | FUEL_PRESS | `fuel_pressure_psi` |
| 4 | FUEL_LEVEL | `fuel_level_pct` |

### Scaling

Each channel linearly maps ADC counts to engineering units:
- `adc_min` = value at 0 ADC counts (0V sensor output after any divider)
- `adc_max` = value at 4095 ADC counts (3.3V ADC rail)

For a 0–5V sensor through a 10k/20k divider: 5V → 3.33V at ADC pin. Set
`adc ch0 max 100` if your sensor is a 0–5V / 0–100 PSI transducer.
The divider is already absorbed — the code only sees what arrives at the GPIO.

### CLI

```
adc                    → list all 4 channels (pin, func, range, state)
adc ch0 on             → enable ch0 (takes effect next 50ms cycle)
adc ch0 off            → disable ch0
adc ch0 func 1         → assign OIL_PRESS function
adc ch0 pin 34         → set GPIO 34 (must be valid ADC1 pin)
adc ch0 min 0          → engineering value at 0V ADC input
adc ch0 max 100        → engineering value at 3.3V ADC input
adc ch1 func 2         → assign ch1 to BOOST
adc ch1 max 35         → 0–35 PSI boost sensor
```

All changes persist to NVS immediately.

---

## Strapping Pins — Do Not Use

These GPIOs are sampled by the ESP32 bootrom and must not be driven by
external circuits at power-on:

| GPIO | Function | Action |
|---|---|---|
| 0 | Boot mode | Leave unconnected |
| 2 | Onboard LED / boot | Use only as status LED |
| 5 | VSPI CS0 | Used as MAX6675 CS — CS idles HIGH (chip deselected), satisfies strapping requirement |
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
| 0x288 | `feat_can_temps` | Coolant temp | `CAN_BYTE_COOLANT`=1 — VAG encoding: raw=(°C×0.75)+48 |
| 0x290 | `feat_can_boost` | MAP/boost kPa | `CAN_BYTE_MAP`=2 × `CAN_BOOST_MULTIPLIER`=2 — **verify with sniffer; absent on some variants** |
| 0x380 | `feat_can_preheat` | Outside air temp + glow preheat | `CAN_BYTE_T_AUS`=1 (VAG encoded → `iat_c`), `CAN_BYTE_PREHEAT`=0 bit `CAN_BIT_PREHEAT`=0x01 |
| 0x480 | `feat_can_torque` | Motor5 MUX — MIL + cruise + glow + torque | Byte 1 (`CAN_BYTE_LAMPS`): `CAN_BIT_GLOWPLUG`=0x02, `CAN_BIT_MIL_MOTOR5`=0x08; Byte 6 (`CAN_BYTE_STATUS6`): `CAN_BIT_CRUISE_M5`=0x04, MIL type bits[7:4]; MUX code 0x00 → info×10 = Nm |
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
| 3 | IAT | CAN 0x380 Motor3 (T_AUS) — requires `feat_can_preheat` | °C | High = bad |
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

| Screen | Layout | Sensor A | Sensor B | Notes |
|---|---|---|---|---|
| OLED 1 (GPIO 21/22) | WIDE | EGT (big, left) | TRQ (small, right) | `s1_wide_right=0` |
| OLED 2 (GPIO 26/27) | WIDE | OILT (small, left) | RPM (big, right) | `s2_wide_right=1` |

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
| `out` | List L293D channel function assignments |
| `out ch<1-4> <0-8>` | Assign a channel to a function — takes effect immediately |
| `neo` | List NeoPixel pixel function assignments |
| `neo px<0-7> <0-7>` | Assign a pixel to a function — takes effect immediately |
| `adc` | List ADC input channel config (pin, func, range, state) |
| `adc ch<0-3> <sub> <val>` | Set pin / func / min / max / on / off — saves to NVS immediately |
| `sim` | Show simulation mode status and injected values |
| `sim on / sim off` | Enable/disable simulation mode (bypasses hardware) |
| `sim demo` | Load a running-engine test scenario |
| `sim set <field> <val>` | Inject a DashData field value |
| `reset` | Restore all factory defaults |
| `crash` | Print last crash/watchdog log from NVS |
| `tasks` | FreeRTOS task health — stack HWM, priority |
| `reboot` | Restart the ESP32 |

### Display config fields (`disp`)

| Field | Default | Description |
|---|---|---|
| `s1_layout` | 2 | OLED 1 layout: 0=DOUBLE 1=SINGLE 2=WIDE 3=TRIPLE |
| `s2_layout` | 2 | OLED 2 layout |
| `s1a` | 0 (EGT) | OLED 1 primary sensor ID |
| `s1b` | 5 (TRQ) | OLED 1 secondary sensor ID |
| `s1c` | 0 (EGT) | OLED 1 tertiary sensor ID (TRIPLE panel C / WIDE alt) |
| `s2a` | 1 (OILT) | OLED 2 primary sensor ID |
| `s2b` | 4 (RPM) | OLED 2 secondary sensor ID |
| `s2c` | 6 (OIL%) | OLED 2 tertiary sensor ID |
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
| `oil_pressure_low_psi` | 10.0 | Low oil pressure MIL + oil_low pixel trigger PSI |
| `coolant_high_c` | 105 | Coolant warn threshold °C — MIL trigger + NeoPixel orange |
| `coolant_danger_c` | 115 | Coolant danger threshold °C — NeoPixel red |
| `neopixel_count` | 8 | Number of LEDs in NeoPixel strip |
| `neopixel_brightness` | 128 | NeoPixel brightness 0-255 |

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
| `feat_cantx_kombi1` | 0 | Transmit Kombi1 0x320 speed to ECU |
| `feat_cantx_kombi2` | 0 | Transmit Kombi2 0x420 temps to ECU |
| `feat_ambient_temp` | 0 | Use IAT as outside temp in Kombi2 |

ADC input channels (oil pressure, boost, fuel pressure, fuel level) are not feature flags —
they are configured and enabled individually via the `adc` command. See **ADC Input Channels** above.

### CAN RX frame flags

Disable individual frames that your ECU does not broadcast. The display panel for a
disabled sensor shows `---`. If all five are off **and** both TX flags are also off,
the TWAI driver is not started at all.

| Flag | Default | Frame | Description |
|---|---|---|---|
| `feat_can_rpm` | 1 | 0x280 Motor1 | RPM + engine load |
| `feat_can_temps` | 1 | 0x288 Motor2 | Coolant temp |
| `feat_can_boost` | 0 | 0x290 | MAP / boost kPa — **opt-in, verify on your ECU first** |
| `feat_can_preheat` | 0 | 0x380 Motor3 | Outside air temp (→ `iat_c`) + glow plug preheat signal — **opt-in, verify 0x380 on your ECU** |
| `feat_can_torque` | 1 | 0x480/0x488 | Engine max torque + actual/desired torque + MIL + cruise + glow |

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
0x290, 0x480 match expected byte layouts. Confirm ECU accepts 0x320 Kombi1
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

### 4. ADC channels (oil pressure, boost, fuel)
- Enable the relevant channel: `adc ch0 on` (oil pressure), `adc ch1 on` (boost)
- With a reference gauge in parallel at idle and load
- If reading reads high/low, adjust `adc ch0 max <val>` — this is the engineering-unit value
  at 3.3V ADC input (absorbs any voltage divider)
- `oil_psi_max` (via `cal`) sets the L293D oil gauge full-deflection scale — set to match `adc ch0 max`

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
task_can     10ms  ──┐          task_outputs  20ms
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
        ├── task_sensors   MAX6675 EGT, 4-channel configurable ADC inputs, VSS PCNT
        ├── task_pmm       Oil Level/Temp sensor pulse decoder
        ├── task_outputs   L293D 4-channel generic output driver + tach LEDC
        ├── task_display   Dual SSD1306 OLED — 4 layouts, 8 sensors, live config
        ├── task_lights    NeoPixel WS2812B — per-pixel function assignment + blink patterns
        └── task_cli       Serial CLI — show/cal/disp/feat/out/neo/adc/sim/tasks/crash/reboot
```
