#include "task_lights.h"
#include "../config.h"
#include "../shared_data.h"
#include "../nvs_config.h"
#include "../task_wdt.h"
#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

// ============================================================
//  task_lights.cpp
//  Drives NeoPixel WS2812B strip (PIN_NEOPIXEL / GPIO 4).
//
//  Each pixel has an independently assigned function (NEO_FUNC_*),
//  configured via CLI:  neo px<0-7> <func_id>
//  Changes persist to NVS and take effect on the next render cycle.
//
//  Function IDs (NEO_FUNC_* in config.h):
//    0 = none      — pixel off
//    1 = MIL       — blink pattern varies by mil_type (see below)
//    2 = cruise    — green solid when cruise control active
//    3 = glow      — amber solid when glow plug indicator on
//    4 = preheat   — blue solid when preheat needed (VGL_B)
//    5 = coolant   — orange=warn, red=danger threshold exceeded
//    6 = oil_low   — red 4 Hz blink when oil pressure below threshold
//    7 = can_err   — white fast blink on CAN bus error
//
//  MIL blink patterns by mil_type (from Motor5 byte 6 upper nibble):
//    0 (none/unknown) — slow blink RED   (500ms on/off)
//    1 (Engine)       — triple pulse RED  (120ms × 3, 700ms pause)
//    2 (Emissions)    — slow blink ORANGE (500ms on/off)
//    3 (Too Fast)     — double pulse YELLOW (150ms × 2, 600ms pause)
//  oil_low / coolant without ECU MIL → slow blink RED (fallback)
// ============================================================

// ── Blink pattern ─────────────────────────────────────────────
struct BlinkPattern {
    uint16_t on_ms;
    uint16_t off_ms;
    uint8_t  pulses;
    uint16_t pause_ms;
};

static const BlinkPattern PAT_SLOW   = { 500, 500, 1,   0 };
static const BlinkPattern PAT_FAST   = { 125, 125, 1,   0 };
static const BlinkPattern PAT_DOUBLE = { 150, 150, 2, 600 };
static const BlinkPattern PAT_TRIPLE = { 120, 100, 3, 700 };

// millis()-based: no per-pixel state, deterministic, all pixels sync
static bool isOn(const BlinkPattern& p) {
    uint32_t pulseSpan = (uint32_t)p.on_ms + p.off_ms;
    uint32_t cycle     = pulseSpan * p.pulses + p.pause_ms;
    if (cycle == 0) return false;
    uint32_t t = millis() % cycle;
    for (uint8_t i = 0; i < p.pulses; i++) {
        uint32_t s = i * pulseSpan;
        if (t >= s && t < s + p.on_ms) return true;
    }
    return false;
}

// ── NeoPixel colors ──────────────────────────────────────────
static const uint32_t NEO_OFF          = 0;
static const uint32_t NEO_MIL_RED      = Adafruit_NeoPixel::Color(255,   0,   0);
static const uint32_t NEO_MIL_ORANGE   = Adafruit_NeoPixel::Color(255,  80,   0);
static const uint32_t NEO_MIL_YELLOW   = Adafruit_NeoPixel::Color(255, 200,   0);
static const uint32_t NEO_CRUISE_GRN   = Adafruit_NeoPixel::Color(  0, 200,   0);
static const uint32_t NEO_PREHEAT_BLUE = Adafruit_NeoPixel::Color(  0,  80, 255);
static const uint32_t NEO_TEMP_ORANGE  = Adafruit_NeoPixel::Color(255,  80,   0);
static const uint32_t NEO_TEMP_RED     = Adafruit_NeoPixel::Color(255,   0,   0);
static const uint32_t NEO_GLOW_AMB     = Adafruit_NeoPixel::Color(255, 140,   0);
static const uint32_t NEO_OILLOW_RED   = Adafruit_NeoPixel::Color(255,   0,   0);
static const uint32_t NEO_CANERR_WHITE = Adafruit_NeoPixel::Color(255, 255, 255);

// ── Per-pixel color resolver ──────────────────────────────────
static uint32_t pixelColor(uint8_t func, const DashData& d, const CalConfig& cfg) {
    bool oilLow = (d.oil_pressure_psi < cfg.oil_pressure_low_psi
                   && d.oil_pressure_psi > 0.5f);   // ignore sensor-off
    bool canErr = (d.can_error_flags & 0x02) != 0;

    switch (func) {

    case NEO_FUNC_NONE:
        return NEO_OFF;

    case NEO_FUNC_MIL: {
        bool tempHigh = (d.coolant_temp_c > cfg.coolant_high_c);
        bool milAny   = d.mil_on || oilLow || tempHigh;
        if (!milAny) return NEO_OFF;
        if (d.mil_on) {
            switch (d.mil_type) {
            case 1: return isOn(PAT_TRIPLE) ? NEO_MIL_RED    : NEO_OFF;  // Engine
            case 2: return isOn(PAT_SLOW)   ? NEO_MIL_ORANGE : NEO_OFF;  // Emissions
            case 3: return isOn(PAT_DOUBLE) ? NEO_MIL_YELLOW : NEO_OFF;  // Too Fast
            default:return isOn(PAT_SLOW)   ? NEO_MIL_RED    : NEO_OFF;
            }
        }
        return isOn(PAT_SLOW) ? NEO_MIL_RED : NEO_OFF;  // oil/temp without ECU MIL
    }

    case NEO_FUNC_CRUISE:
        return d.cruise_on ? NEO_CRUISE_GRN : NEO_OFF;

    case NEO_FUNC_GLOW:
        return d.glow_plug_on ? NEO_GLOW_AMB : NEO_OFF;

    case NEO_FUNC_PREHEAT:
        return d.preheat_on ? NEO_PREHEAT_BLUE : NEO_OFF;

    case NEO_FUNC_COOLANT:
        if (d.coolant_temp_c > cfg.coolant_danger_c) return NEO_TEMP_RED;
        if (d.coolant_temp_c > cfg.coolant_high_c)   return NEO_TEMP_ORANGE;
        return NEO_OFF;

    case NEO_FUNC_OIL_LOW:
        return (oilLow && isOn(PAT_FAST)) ? NEO_OILLOW_RED : NEO_OFF;

    case NEO_FUNC_CAN_ERR:
        return (canErr && isOn(PAT_FAST)) ? NEO_CANERR_WHITE : NEO_OFF;

    default:
        return NEO_OFF;
    }
}

// ── Startup lamp-test ─────────────────────────────────────────
static void lampTest(Adafruit_NeoPixel* strip) {
    if (!strip) return;
    strip->fill(Adafruit_NeoPixel::Color(255, 255, 255));
    strip->show();
    vTaskDelay(pdMS_TO_TICKS(1000));
    strip->clear();
    strip->show();
}

// ------------------------------------------------------------
void taskLights(void* pvParameters) {
    Serial.println("[LIGHTS] Task started on core " +
                   String(xPortGetCoreID()));

    CalConfig cfg = nvsSnapshot();

    // ── NeoPixel init ─────────────────────────────────────────
    Adafruit_NeoPixel* strip = nullptr;
    if (cfg.feat_neopixel) {
        strip = new Adafruit_NeoPixel(cfg.neopixel_count, PIN_NEOPIXEL,
                                      NEO_GRB + NEO_KHZ800);
        strip->begin();
        strip->setBrightness(cfg.neopixel_brightness);
        strip->clear();
        strip->show();
        Serial.printf("[LIGHTS] NeoPixel: %u LEDs on GPIO %d, brightness %u\n",
                      cfg.neopixel_count, PIN_NEOPIXEL, cfg.neopixel_brightness);
    }

    lampTest(strip);
    wdtSubscribe();

    DashData data = {};

    for (;;) {
        if (xQueuePeek(dashDataQueue, &data, pdMS_TO_TICKS(25)) == pdTRUE) {

            CalConfig liveCfg = nvsSnapshot();

            if (strip && liveCfg.feat_neopixel) {
                if (strip->getBrightness() != liveCfg.neopixel_brightness)
                    strip->setBrightness(liveCfg.neopixel_brightness);

                uint8_t n = liveCfg.neopixel_count < NEO_MAX_PIXELS
                            ? liveCfg.neopixel_count : NEO_MAX_PIXELS;
                for (uint8_t i = 0; i < n; i++) {
                    strip->setPixelColor(i, pixelColor(liveCfg.neo_px_func[i],
                                                       data, liveCfg));
                }
                strip->show();
            }
        }

        wdtFeed();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
