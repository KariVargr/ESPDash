#include "task_display.h"
#include "../config.h"
#include "../shared_data.h"
#include "../nvs_config.h"
#include "../task_wdt.h"
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ============================================================
//  task_display.cpp
//  Drives two 0.91" 128×32 SSD1306 OLEDs.
//
//  OLED 1 (Wire  / GPIO 21,22): CalConfig.s1_layout / s1a/b/c
//  OLED 2 (Wire1 / GPIO 26,27): CalConfig.s2_layout / s2a/b/c
//
//  Layout modes per screen (independent):
//    DOUBLE  — equal 64px split, vertical label column
//    SINGLE  — full 128px, max number size
//    WIDE    — 2:1 split (85px + 42px), large=PanelVert, small=PanelTop
//    TRIPLE  — 3 equal panels (~42px each), all use PanelTop
//
//  Alert states:
//    Normal  → white on black
//    Warn    → black on white (panel inverted)
//    Danger  → 4 Hz blink (125ms) between inverted and normal
//
//  Sensors 6 (OIL%) and 7 (OIL P) are inverted — alert when LOW.
// ============================================================

#define BLINK_MS   125       // 4 Hz half-period
#define LABEL_W      7       // vertical label column width (PanelVert)
#define HEADER_H     8       // top label row height — 1 char (PanelTop)
#define BAR_H        3       // threshold bar height
#define OLED_W     128
#define OLED_H      32

// WIDE layout: small panel = 1/3, large panel = remaining - 1 divider
#define WIDE_SML   (OLED_W / 3)            // 42 px
#define WIDE_BIG   (OLED_W - WIDE_SML - 1) // 85 px

static Adafruit_SSD1306 display1(OLED_W, OLED_H, &Wire,  -1);
static Adafruit_SSD1306 display2(OLED_W, OLED_H, &Wire1, -1);

// ── Sensor static metadata ────────────────────────────────────
struct SensorMeta { const char* label; bool inv; };
static const SensorMeta SMETA[SENS_COUNT] = {
    { "EGT",  false },   // 0
    { "OILT", false },   // 1
    { "BST",  false },   // 2
    { "IAT",  false },   // 3
    { "RPM",  false },   // 4
    { "TRQ",  false },   // 5
    { "OIL",  true  },   // 6 inverted
    { "OILP", true  },   // 7 inverted
};

// ── Alert state ────────────────────────────────────────────────
enum AlertState { NORMAL, WARN, DANGER };

static AlertState alertSt(float v, float wT, float dT, bool inv) {
    if (inv) {
        if (v <= dT) return DANGER;
        if (v <= wT) return WARN;
        return NORMAL;
    }
    if (v >= dT) return DANGER;
    if (v >= wT) return WARN;
    return NORMAL;
}

// ── Per-sensor display data ───────────────────────────────────
struct SDisp {
    float raw, maxV, warnT, dangerT;
    bool  inv;
    const char* label;
    char  val[8];
    char  unit[6];
};

static SDisp buildSDisp(uint8_t sid, const DashData& d, const CalConfig& cfg) {
    SDisp s = {};
    s.label = SMETA[sid].label;
    s.inv   = SMETA[sid].inv;

    switch (sid) {
    case SENS_EGT:
        s.raw = d.egt_celsius;
        s.maxV = 950; s.warnT = cfg.egt_warn; s.dangerT = cfg.egt_danger;
        if (s.raw < 0) snprintf(s.val, sizeof s.val, "---");
        else           snprintf(s.val, sizeof s.val, "%d", (int)s.raw);
        snprintf(s.unit, sizeof s.unit, "\xf8""C");
        break;

    case SENS_OILT:
        s.raw = d.oil_temp_c;
        s.maxV = 160; s.warnT = cfg.oilt_warn; s.dangerT = cfg.oilt_danger;
        if (d.oil_temp_c == 0) snprintf(s.val, sizeof s.val, "---");
        else                   snprintf(s.val, sizeof s.val, "%d", (int)s.raw);
        snprintf(s.unit, sizeof s.unit, "\xf8""C");
        break;

    case SENS_BOOST: {
        float kpa = (float)d.map_kpa - 101.325f;
        if (kpa < 0) kpa = 0;
        if (cfg.boost_bar) {
            s.raw     = kpa * 0.01f;
            s.maxV    = 3.0f;
            s.warnT   = cfg.boost_warn_psi  * 0.0689476f;
            s.dangerT = cfg.boost_danger_psi * 0.0689476f;
            snprintf(s.val,  sizeof s.val,  "%.1f", s.raw);
            snprintf(s.unit, sizeof s.unit, "bar");
        } else {
            s.raw     = kpa * 0.145038f;
            s.maxV    = 45.0f;
            s.warnT   = cfg.boost_warn_psi;
            s.dangerT = cfg.boost_danger_psi;
            snprintf(s.val,  sizeof s.val,  "%d", (int)s.raw);
            snprintf(s.unit, sizeof s.unit, "PSI");
        }
        break;
    }

    case SENS_IAT:
        s.raw = d.iat_c;
        s.maxV = 80; s.warnT = cfg.iat_warn; s.dangerT = cfg.iat_danger;
        snprintf(s.val,  sizeof s.val,  "%d", (int)s.raw);
        snprintf(s.unit, sizeof s.unit, "\xf8""C");
        break;

    case SENS_RPM:
        s.raw = d.rpm;
        s.maxV = 5000; s.warnT = cfg.rpm_warn; s.dangerT = cfg.rpm_danger;
        snprintf(s.val,  sizeof s.val,  "%d", (int)s.raw);
        s.unit[0] = '\0';
        break;

    case SENS_TORQUE:
        s.raw     = d.torque_actual_nm;
        s.maxV    = (d.torque_max_nm > 0) ? (float)d.torque_max_nm : 450.0f;
        s.warnT   = cfg.trq_warn_nm;
        s.dangerT = cfg.trq_danger_nm;
        snprintf(s.val,  sizeof s.val,  "%d", (int)s.raw);
        snprintf(s.unit, sizeof s.unit, "Nm");
        break;

    case SENS_OILLVL:
        s.raw = d.oil_level;
        s.maxV = 100; s.warnT = cfg.oillvl_warn; s.dangerT = cfg.oillvl_danger;
        if (d.oil_level == 0) snprintf(s.val, sizeof s.val, "---");
        else                  snprintf(s.val, sizeof s.val, "%d", (int)s.raw);
        snprintf(s.unit, sizeof s.unit, "%%");
        break;

    case SENS_OILPRS:
        if (cfg.oilprs_psi) {
            s.raw     = d.oil_pressure_psi;
            s.maxV    = 100.0f;
            s.warnT   = cfg.oilprs_warn_psi;
            s.dangerT = cfg.oilprs_danger_psi;
            snprintf(s.val,  sizeof s.val,  "%d", (int)s.raw);
            snprintf(s.unit, sizeof s.unit, "PSI");
        } else {
            s.raw     = d.oil_pressure_psi * 0.0689476f;
            s.maxV    = 7.0f;
            s.warnT   = cfg.oilprs_warn_psi  * 0.0689476f;
            s.dangerT = cfg.oilprs_danger_psi * 0.0689476f;
            snprintf(s.val,  sizeof s.val,  "%.1f", s.raw);
            snprintf(s.unit, sizeof s.unit, "bar");
        }
        break;

    default:
        snprintf(s.val, sizeof s.val, "---");
        s.unit[0] = '\0';
        break;
    }
    return s;
}

// ── Text size — largest that fits (max textSize 3) ──────────
// Default font: each char = 6*ts wide, 8*ts tall.
static uint8_t calcTs(int availW, int availH, int chars) {
    for (int ts = 3; ts >= 1; ts--) {
        if (chars * 6 * ts <= availW && 8 * ts <= availH)
            return (uint8_t)ts;
    }
    return 1;
}

// ── Threshold bar (3px, bottom of panel) ─────────────────────
static void drawBar(Adafruit_SSD1306& d, int px, int pw,
                    const SDisp& s, bool inv) {
    if (s.maxV <= 0) return;
    float pct   = s.raw < 0 ? 0.0f : (s.raw > s.maxV ? 1.0f : s.raw / s.maxV);
    int   fillW = (int)(pct * pw);
    int   wx    = (int)((s.warnT   / s.maxV) * pw);
    int   dx    = (int)((s.dangerT / s.maxV) * pw);
    int   y     = OLED_H - BAR_H;
    uint16_t bg = inv ? SSD1306_WHITE : SSD1306_BLACK;
    uint16_t fg = inv ? SSD1306_BLACK : SSD1306_WHITE;

    d.fillRect(px, y, pw, BAR_H, bg);
    if (fillW > 0) d.fillRect(px, y, fillW, BAR_H, fg);
    // Tick marks punch gaps at warn and danger positions
    if (wx > 0 && wx < pw) d.drawFastVLine(px + wx, y, BAR_H, bg);
    if (dx > 0 && dx < pw) d.drawFastVLine(px + dx, y, BAR_H, bg);
}

// ── PanelVert: vertical label | centred number | unit ────────
// Panel is [px .. px+pw-1], full screen height.
static void drawPanelVert(Adafruit_SSD1306& d, int px, int pw,
                           const SDisp& s, AlertState st,
                           bool blinkOn, bool showBar) {
    bool     inv  = (st == WARN) || (st == DANGER && blinkOn);
    uint16_t bg   = inv ? SSD1306_WHITE : SSD1306_BLACK;
    uint16_t fg   = inv ? SSD1306_BLACK : SSD1306_WHITE;
    int      barH = showBar ? BAR_H : 0;

    d.fillRect(px, 0, pw, OLED_H, bg);

    // Vertical label — stacked chars, textSize 1 (6×8 each)
    int lblLen = (int)strlen(s.label);
    int lblY   = (OLED_H - lblLen * 8) / 2;
    if (lblY < 0) lblY = 0;
    d.setTextSize(1);
    d.setTextColor(fg);
    for (int i = 0; i < lblLen; i++) {
        char ch[2] = { s.label[i], '\0' };
        d.setCursor(px, lblY + i * 8);
        d.print(ch);
    }

    // Number — centred in area right of label column
    int numX   = px + LABEL_W;
    int numW   = pw - LABEL_W;
    int numH   = OLED_H - barH;
    int chars  = (int)strlen(s.val);
    uint8_t ts = calcTs(numW, numH, chars);
    int valW   = chars * 6 * ts;
    int valX   = numX + (numW - valW) / 2;
    int valY   = (numH - 8 * ts) / 2;

    d.setTextSize(ts);
    d.setTextColor(fg);
    d.setCursor(valX, valY);
    d.print(s.val);

    // Unit — inline right of number if room, else bottom-right of panel
    if (s.unit[0]) {
        int uW     = (int)strlen(s.unit) * 6;
        int numEnd = valX + valW;
        if (numEnd + 2 + uW <= px + pw) {
            d.setTextSize(1);
            d.setTextColor(fg);
            d.setCursor(numEnd + 2, valY + 8 * ts - 8);
            d.print(s.unit);
        } else if (numH - 8 * ts >= 8) {
            d.setTextSize(1);
            d.setTextColor(fg);
            d.setCursor(px + pw - uW - 1, OLED_H - barH - 8);
            d.print(s.unit);
        }
    }

    if (showBar) drawBar(d, px, pw, s, inv);
}

// ── PanelTop: label+unit header | centred number | bar ───────
static void drawPanelTop(Adafruit_SSD1306& d, int px, int pw,
                          const SDisp& s, AlertState st,
                          bool blinkOn, bool showBar) {
    bool     inv  = (st == WARN) || (st == DANGER && blinkOn);
    uint16_t bg   = inv ? SSD1306_WHITE : SSD1306_BLACK;
    uint16_t fg   = inv ? SSD1306_BLACK : SSD1306_WHITE;
    int      barH = showBar ? BAR_H : 0;

    d.fillRect(px, 0, pw, OLED_H, bg);

    // Header row: label left, unit right
    d.setTextSize(1);
    d.setTextColor(fg);
    d.setCursor(px + 1, 0);
    d.print(s.label);
    if (s.unit[0]) {
        int uW = (int)strlen(s.unit) * 6;
        d.setCursor(px + pw - uW - 1, 0);
        d.print(s.unit);
    }

    // Number — centred below header
    int numH  = OLED_H - HEADER_H - barH;
    int chars = (int)strlen(s.val);
    uint8_t ts = calcTs(pw, numH, chars);
    int valW   = chars * 6 * ts;
    int valX   = px + (pw - valW) / 2;
    int valY   = HEADER_H + (numH - 8 * ts) / 2;

    d.setTextSize(ts);
    d.setTextColor(fg);
    d.setCursor(valX, valY);
    d.print(s.val);

    if (showBar) drawBar(d, px, pw, s, inv);
}

// ── Divider ───────────────────────────────────────────────────
static void divider(Adafruit_SSD1306& d, int x) {
    d.drawFastVLine(x, 2, OLED_H - 4, SSD1306_WHITE);
}

// ── Layout renderers ──────────────────────────────────────────
static AlertState stOf(const SDisp& s) {
    return alertSt(s.raw, s.warnT, s.dangerT, s.inv);
}

static void renderSingle(Adafruit_SSD1306& d, uint8_t sa,
                          const DashData& dd, const CalConfig& cfg, bool blink) {
    SDisp a = buildSDisp(sa, dd, cfg);
    drawPanelVert(d, 0, OLED_W, a, stOf(a), blink, cfg.show_bar);
}

static void renderDouble(Adafruit_SSD1306& d, uint8_t sa, uint8_t sb,
                          const DashData& dd, const CalConfig& cfg, bool blink) {
    SDisp a = buildSDisp(sa, dd, cfg);
    SDisp b = buildSDisp(sb, dd, cfg);
    AlertState stA = stOf(a), stB = stOf(b);

    int half = OLED_W / 2;           // 64
    drawPanelVert(d, 0,      half,   a, stA, blink, cfg.show_bar);
    drawPanelVert(d, half+1, half-1, b, stB, blink, cfg.show_bar);

    // Divider only when neither panel is inverted
    bool iA = (stA == WARN) || (stA == DANGER && blink);
    bool iB = (stB == WARN) || (stB == DANGER && blink);
    if (!iA && !iB) divider(d, half);
}

static void renderWide(Adafruit_SSD1306& d, uint8_t sa, uint8_t sb,
                        const DashData& dd, const CalConfig& cfg,
                        bool blink, bool bigRight) {
    SDisp a = buildSDisp(sa, dd, cfg);
    SDisp b = buildSDisp(sb, dd, cfg);
    AlertState stA = stOf(a), stB = stOf(b);

    if (bigRight) {
        // sa = small (left), sb = big (right)
        drawPanelTop( d, 0,          WIDE_SML, a, stA, blink, cfg.show_bar);
        divider(d, WIDE_SML);
        drawPanelVert(d, WIDE_SML+1, WIDE_BIG, b, stB, blink, cfg.show_bar);
    } else {
        // sa = big (left), sb = small (right)
        drawPanelVert(d, 0,          WIDE_BIG, a, stA, blink, cfg.show_bar);
        divider(d, WIDE_BIG);
        drawPanelTop( d, WIDE_BIG+1, WIDE_SML, b, stB, blink, cfg.show_bar);
    }
}

static void renderTriple(Adafruit_SSD1306& d, uint8_t sa, uint8_t sb, uint8_t sc,
                          const DashData& dd, const CalConfig& cfg, bool blink) {
    SDisp a = buildSDisp(sa, dd, cfg);
    SDisp b = buildSDisp(sb, dd, cfg);
    SDisp c = buildSDisp(sc, dd, cfg);

    // 3 equal panels: w | 1 | w | 1 | rem = 128
    int w   = (OLED_W - 2) / 3;        // 42
    int rem = OLED_W - 2 - w * 2;      // 42 (or 43 if rounding)
    drawPanelTop(d, 0,       w,   a, stOf(a), blink, cfg.show_bar);
    divider(d, w);
    drawPanelTop(d, w+1,     w,   b, stOf(b), blink, cfg.show_bar);
    divider(d, w*2+1);
    drawPanelTop(d, w*2+2,   rem, c, stOf(c), blink, cfg.show_bar);
}

// ── Screen dispatcher ─────────────────────────────────────────
static void renderScreen(Adafruit_SSD1306& d, uint8_t layout, bool wideRight,
                          uint8_t sa, uint8_t sb, uint8_t sc,
                          const DashData& dd, const CalConfig& cfg, bool blink) {
    d.clearDisplay();

    switch (layout) {
    case LAYOUT_SINGLE: renderSingle(d, sa,         dd, cfg, blink); break;
    case LAYOUT_WIDE:   renderWide(  d, sa, sb,     dd, cfg, blink, wideRight); break;
    case LAYOUT_TRIPLE: renderTriple(d, sa, sb, sc, dd, cfg, blink); break;
    default:            renderDouble(d, sa, sb,     dd, cfg, blink); break;
    }

    // CAN bus error indicator — 4×4 px dot, top-right corner
    if (dd.can_error_flags & 0x02) d.fillRect(124, 0, 4, 4, SSD1306_WHITE);

    d.display();
}

// ── No-data screen ────────────────────────────────────────────
static void showWaiting(Adafruit_SSD1306& d) {
    d.clearDisplay();
    d.setTextSize(1);
    d.setTextColor(SSD1306_WHITE);
    d.setCursor(16, 12);
    d.print("Waiting CAN...");
    d.display();
}

// ── Splash ────────────────────────────────────────────────────
static void showSplash() {
    auto splash = [](Adafruit_SSD1306& d, const char* l1, const char* l2) {
        d.clearDisplay();
        d.setTextSize(1);
        d.setTextColor(SSD1306_WHITE);
        d.setCursor(10, 8);  d.print(l1);
        d.setCursor(10, 20); d.print(l2);
        d.display();
    };
    splash(display1, SPLASH1_LINE1, SPLASH1_LINE2);
    splash(display2, SPLASH2_LINE1, SPLASH2_LINE2);
    vTaskDelay(pdMS_TO_TICKS(SPLASH_MS));
}

// ── Display init ──────────────────────────────────────────────
static bool initDisplays() {
    Wire.begin(PIN_I2C0_SDA, PIN_I2C0_SCL);
    if (!display1.begin(SSD1306_SWITCHCAPVCC, OLED1_ADDRESS)) {
        Serial.println("[DISPLAY] OLED 1 failed — check GPIO 21/22");
        return false;
    }
    display1.clearDisplay();
    display1.setTextColor(SSD1306_WHITE);
    display1.cp437(true);
    display1.display();
    Serial.println("[DISPLAY] OLED 1 ready");

    Wire1.begin(PIN_I2C1_SDA, PIN_I2C1_SCL);
    if (!display2.begin(SSD1306_SWITCHCAPVCC, OLED2_ADDRESS)) {
        Serial.println("[DISPLAY] OLED 2 failed — check GPIO 26/27");
        return false;
    }
    display2.clearDisplay();
    display2.setTextColor(SSD1306_WHITE);
    display2.cp437(true);
    display2.display();
    Serial.println("[DISPLAY] OLED 2 ready");

    return true;
}

// ── Task entry ────────────────────────────────────────────────
void taskDisplay(void* pvParameters) {
    Serial.println("[DISPLAY] Task started on core " + String(xPortGetCoreID()));

    if (!initDisplays()) {
        Serial.println("[DISPLAY] Init failed — displays optional, task parked");
        for (;;) vTaskDelay(pdMS_TO_TICKS(5000));
    }

    showSplash();
    wdtSubscribe();

    DashData data    = {};
    bool     blinkOn = true;
    uint32_t lastBlink = millis();

    for (;;) {
        uint32_t now = millis();
        if (now - lastBlink >= BLINK_MS) {
            blinkOn   = !blinkOn;
            lastBlink = now;
        }

        if (xQueuePeek(dashDataQueue, &data, pdMS_TO_TICKS(50)) == pdTRUE) {
            CalConfig cfg = nvsSnapshot();
            renderScreen(display1, cfg.s1_layout, cfg.s1_wide_right,
                         cfg.s1a, cfg.s1b, cfg.s1c, data, cfg, blinkOn);
            renderScreen(display2, cfg.s2_layout, cfg.s2_wide_right,
                         cfg.s2a, cfg.s2b, cfg.s2c, data, cfg, blinkOn);
        } else {
            showWaiting(display1);
            showWaiting(display2);
        }

        wdtFeed();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
