#include "task_outputs.h"
#include "../config.h"
#include "../shared_data.h"
#include "../nvs_config.h"
#include "../task_wdt.h"
#include <Arduino.h>

// ============================================================
//  task_outputs.cpp
//  Drives the tach and 4 generic L293D output channels on core 1.
//
//  Each channel is independently assigned a function via NVS
//  field ch1_func .. ch4_func. Change at runtime via CLI:
//    out          → list current assignments
//    out ch1 3    → assign CH1 to MIL light (takes effect next cycle)
//
//  L293D inverted drive (VCC2 = 12V):
//    duty = 0           → IN=LOW  → output=GND → load ON  / gauge max
//    duty = CH_DUTY_MAX → IN=HIGH → output=12V → load OFF / gauge min
//
//  Gauge functions use PWM duty proportional to sensor value,
//  with slew limiting to prevent needle snap. Light functions
//  write binary 0 (ON) or CH_DUTY_MAX (OFF). MIL blinks.
//
//  Channel defaults (matching old fixed hardware):
//    CH1 (GPIO 33) → coolant gauge
//    CH2 (GPIO 32) → oil pressure gauge
//    CH3 (GPIO 14) → MIL light
//    CH4 (GPIO 13) → cruise light
// ============================================================

// ── Channel hardware tables ──────────────────────────────────
static const uint8_t CH_PINS[4] = { PIN_CH1, PIN_CH2, PIN_CH3, PIN_CH4 };
static const uint8_t CH_LEDC[4] = { CH1_LEDC_CHANNEL, CH2_LEDC_CHANNEL,
                                     CH3_LEDC_CHANNEL, CH4_LEDC_CHANNEL };

// ── L293D channel LEDC init ──────────────────────────────────
static void initChannelLEDC() {
    for (int i = 0; i < 4; i++) {
        ledcSetup(CH_LEDC[i], CH_FREQ_HZ, CH_RES_BITS);
        ledcAttachPin(CH_PINS[i], CH_LEDC[i]);
        ledcWrite(CH_LEDC[i], CH_DUTY_MAX);  // start OFF (inverted: max duty = off)
    }
    Serial.println("[OUT] L293D channels ready on GPIO 33/32/14/13");
}

// ── Tach ─────────────────────────────────────────────────────
static void initTachLEDC() {
    ledcSetup(TACH_LEDC_CHANNEL, 100, TACH_LEDC_RES_BITS);
    ledcAttachPin(PIN_TACH_PWM, TACH_LEDC_CHANNEL);
    ledcWrite(TACH_LEDC_CHANNEL, 0);
    Serial.println("[OUT] Tach LEDC ready on GPIO " + String(PIN_TACH_PWM));
}

static void setTachRPM(uint16_t rpm, uint8_t ppr) {
    if (rpm == 0 || ppr == 0) { ledcWrite(TACH_LEDC_CHANNEL, 0); return; }
    uint32_t freq = (uint32_t)rpm * ppr / 60;
    uint16_t half = (1 << TACH_LEDC_RES_BITS) / 2;
    ledcChangeFrequency(TACH_LEDC_CHANNEL, freq, TACH_LEDC_RES_BITS);
    ledcWrite(TACH_LEDC_CHANNEL, half);
}

// ── Inverted write — L293D active-low output ─────────────────
static inline void chWrite(uint8_t idx, uint16_t duty) {
    ledcWrite(CH_LEDC[idx], CH_DUTY_MAX - duty);
}
static inline void chOn(uint8_t idx)  { ledcWrite(CH_LEDC[idx], 0); }
static inline void chOff(uint8_t idx) { ledcWrite(CH_LEDC[idx], CH_DUTY_MAX); }

// ── Gauge duty computations ──────────────────────────────────
static uint16_t coolantToDuty(uint8_t t, const CalConfig& c) {
    t = constrain(t, c.coolant_min_c, c.coolant_max_c);
    return (uint16_t)map(t, c.coolant_min_c, c.coolant_max_c,
                         c.coolant_duty_min, c.coolant_duty_max);
}

static uint16_t oilPressToDuty(float psi, const CalConfig& c) {
    psi = constrain(psi, 0.0f, c.oil_psi_max);
    float t = (c.oil_psi_max > 0.0f) ? (psi / c.oil_psi_max) : 0.0f;
    return (uint16_t)(c.oil_duty_min + t * (c.oil_duty_max - c.oil_duty_min));
}

static uint16_t oilLevelToDuty(uint8_t pct, const CalConfig& c) {
    pct = constrain(pct, 0, 100);
    return (uint16_t)map(pct, 0, 100, c.oillvl_duty_min, c.oillvl_duty_max);
}

static uint16_t boostToDuty(uint16_t kpa, const CalConfig& c) {
    uint16_t gauge = (kpa > 101) ? (kpa - 101) : 0;
    gauge = constrain(gauge, 0, 150);
    return (uint16_t)map(gauge, 0, 150, c.boost_duty_min, c.boost_duty_max);
}

// ── Slew limiter ─────────────────────────────────────────────
static uint16_t slew(uint16_t cur, uint16_t tgt, uint16_t step) {
    if (tgt > cur) return (uint16_t)min((uint32_t)(cur + step), (uint32_t)tgt);
    if (tgt < cur) return (cur > step) ? (uint16_t)(cur - step) : tgt;
    return cur;
}

// ── Lamp test — brief ON pulse on all 4 channels at boot ─────
static void lampTest() {
    for (int i = 0; i < 4; i++) chOn(i);
    vTaskDelay(pdMS_TO_TICKS(800));
    for (int i = 0; i < 4; i++) chOff(i);
    vTaskDelay(pdMS_TO_TICKS(200));
}

// ============================================================
void taskOutputs(void* pvParameters) {
    Serial.println("[OUT] Task started on core " + String(xPortGetCoreID()));

    initTachLEDC();
    initChannelLEDC();
    lampTest();
    wdtSubscribe();

    DashData data         = {};
    uint16_t slewVal[4]   = {};
    uint8_t  lastFunc[4]  = { 0xFF, 0xFF, 0xFF, 0xFF };
    bool     milState     = false;
    uint32_t lastBlinkMs  = millis();

    for (;;) {
        if (xQueuePeek(dashDataQueue, &data, pdMS_TO_TICKS(20)) == pdTRUE) {
            CalConfig cfg = nvsSnapshot();

            // Tach
            setTachRPM(data.rpm, cfg.tach_ppr);

            // MIL blink state — shared across any channel assigned CH_FUNC_MIL
            uint32_t blinkMs  = (data.can_error_flags & 0x02) ? 125 : 500;
            bool oilLow       = (data.oil_pressure_psi < cfg.oil_pressure_low_psi
                                 && data.oil_pressure_psi > 0.5f);
            bool tempHigh     = (data.coolant_temp_c > cfg.coolant_high_c);
            bool milActive    = data.mil_on || oilLow || tempHigh;

            if (milActive) {
                if (millis() - lastBlinkMs >= blinkMs) {
                    milState    = !milState;
                    lastBlinkMs = millis();
                }
            } else {
                milState = false;
            }

            // Per-channel dispatch
            const uint8_t funcs[4] = {
                cfg.ch1_func, cfg.ch2_func, cfg.ch3_func, cfg.ch4_func
            };

            for (int i = 0; i < 4; i++) {
                uint8_t fn = funcs[i];

                if (fn != lastFunc[i]) {   // function changed — reset slew
                    slewVal[i]  = 0;
                    lastFunc[i] = fn;
                }

                switch (fn) {
                    case CH_FUNC_COOLANT: {
                        uint16_t tgt = coolantToDuty(data.coolant_temp_c, cfg);
                        slewVal[i]   = slew(slewVal[i], tgt, 10);
                        chWrite(i, slewVal[i]);
                        break;
                    }
                    case CH_FUNC_OIL_PRESS: {
                        uint16_t tgt = oilPressToDuty(data.oil_pressure_psi, cfg);
                        slewVal[i]   = slew(slewVal[i], tgt, 10);
                        chWrite(i, slewVal[i]);
                        break;
                    }
                    case CH_FUNC_OIL_LEVEL: {
                        uint16_t tgt = oilLevelToDuty(data.oil_level, cfg);
                        slewVal[i]   = slew(slewVal[i], tgt, 5);
                        chWrite(i, slewVal[i]);
                        break;
                    }
                    case CH_FUNC_BOOST: {
                        uint16_t tgt = boostToDuty(data.map_kpa, cfg);
                        slewVal[i]   = slew(slewVal[i], tgt, 8);
                        chWrite(i, slewVal[i]);
                        break;
                    }
                    case CH_FUNC_MIL:
                        (milActive && milState) ? chOn(i) : chOff(i);
                        break;
                    case CH_FUNC_CRUISE:
                        data.cruise_on ? chOn(i) : chOff(i);
                        break;
                    case CH_FUNC_GLOW:
                        data.glow_plug_on ? chOn(i) : chOff(i);
                        break;
                    case CH_FUNC_PREHEAT:
                        data.preheat_on ? chOn(i) : chOff(i);
                        break;
                    case CH_FUNC_NONE:
                    default:
                        chOff(i);
                        break;
                }
            }
        }

        wdtFeed();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
