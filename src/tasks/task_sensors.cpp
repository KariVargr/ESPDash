#include "task_sensors.h"
#include "task_can.h"
#include "../config.h"
#include "../shared_data.h"
#include "../sim_data.h"
#include "driver/pcnt.h"
#include "../task_wdt.h"
#include <Arduino.h>
#include <SPI.h>

// ============================================================
//  task_sensors.cpp
//  Reads non-CAN sensors on core 0:
//
//  Oil pressure — 0-5V transducer on ADC1 GPIO 34 via 10k/20k divider
//  EGT          — MAX6675 K-type thermocouple via hardware VSPI
//  Vehicle speed — 4PPM VSS pulse via ESP32 PCNT unit 0 on GPIO 35
//
//  RPM is NOT read here — it comes from CAN 0x280 in task_can.
//  Tach OUTPUT (3 pulses/rev square wave) is in task_outputs via LEDC.
//
//  Pushes updated DashData to dashDataQueue every 50ms.
// ============================================================

// Oil Level/Temp sensor globals — written by task_pmm (ISR), read each sensor cycle
volatile uint8_t g_pmm_oil_temp_c = 0;
volatile uint8_t g_pmm_oil_level  = 0;
// MAX6675 is SPI mode 0, CPOL=0 CPHA=0, MSB first, max 4.3 MHz
// Read-only — no MOSI needed. CS is active LOW.
// Conversion takes ~170ms internally so reading faster than
// that returns the previous result — 200ms poll cadence is ideal.

static SPIClass vspi(VSPI);

static void initMAX6675() {
    vspi.begin(PIN_SPI_SCK, PIN_SPI_MISO, -1, PIN_MAX6675_CS);
    pinMode(PIN_MAX6675_CS, OUTPUT);
    digitalWrite(PIN_MAX6675_CS, HIGH);
    Serial.println("[SENSORS] MAX6675 SPI ready");
}

static float readMAX6675() {
    digitalWrite(PIN_MAX6675_CS, LOW);
    delayMicroseconds(2);                       // CS setup time

    // Clock in 16 bits at 1 MHz (well within MAX6675 4.3MHz max)
    uint16_t raw = vspi.transfer16(0x0000);

    digitalWrite(PIN_MAX6675_CS, HIGH);

    // Bit 2 = open thermocouple / no sensor flag
    if (raw & 0x04) return -1.0f;

    // Bits 14:3 = 12-bit temperature, 0.25°C resolution
    return ((raw >> 3) & 0x0FFF) * 0.25f;
}

// ── PCNT — hardware pulse counter for VSS ───────────────────
// Counts rising edges on GPIO 35 from the 4PPM speed sensor.
// Speed is calculated every VSS_CALC_INTERVAL_MS by reading
// the counter, clearing it, and computing m/s → km/h.

static void initPCNT() {
    pcnt_config_t cfg      = {};
    cfg.pulse_gpio_num     = PIN_VSS_PULSE;
    cfg.ctrl_gpio_num      = PCNT_PIN_NOT_USED;
    cfg.channel            = PCNT_CHANNEL_0;
    cfg.unit               = PCNT_UNIT_0;
    cfg.pos_mode           = PCNT_COUNT_INC;    // count rising edges
    cfg.neg_mode           = PCNT_COUNT_DIS;
    cfg.lctrl_mode         = PCNT_MODE_KEEP;
    cfg.hctrl_mode         = PCNT_MODE_KEEP;
    cfg.counter_h_lim      = 32767;
    cfg.counter_l_lim      = 0;

    pcnt_unit_config(&cfg);
    pcnt_counter_pause(PCNT_UNIT_0);
    pcnt_counter_clear(PCNT_UNIT_0);
    pcnt_counter_resume(PCNT_UNIT_0);

    Serial.println("[SENSORS] PCNT VSS ready on GPIO " +
                   String(PIN_VSS_PULSE));
}

static uint16_t calcSpeedKMH(int16_t pulses, uint32_t intervalMs) {
    if (intervalMs == 0 || pulses <= 0) return 0;
    // pulses / VSS_PULSES_PER_METER = metres travelled
    // metres / (intervalMs / 1000) = m/s
    // m/s × 3.6 = km/h
    float metres = (float)pulses / VSS_PULSES_PER_METER;
    float mps    = metres / (intervalMs / 1000.0f);
    return (uint16_t)(mps * 3.6f);
}

// ── ADC oil pressure ─────────────────────────────────────────
// 0-5V transducer scaled to 0-3.3V via 10k/20k divider on ADC1.
// ADC2 is NOT used — it conflicts with WiFi/BT even when idle.
// Average 16 samples to smooth ADC nonlinearity near the rails.

static float readOilPressurePSI() {
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) {
        sum += analogRead(PIN_OIL_PRESSURE_ADC);
        delayMicroseconds(50);
    }
    float counts     = sum / 16.0f;
    float adcVolts   = (counts / ADC_MAX_COUNTS) * ADC_VREF;
    float sensorVolts = adcVolts / VDIV_RATIO;          // undo divider
    float psi        = (sensorVolts / OIL_PRESSURE_MAX_VOLTS)
                       * OIL_PRESSURE_MAX_PSI;
    return constrain(psi, 0.0f, OIL_PRESSURE_MAX_PSI);
}

// ── Task entry point ─────────────────────────────────────────
void taskSensors(void* pvParameters) {
    Serial.println("[SENSORS] Task started on core " +
                   String(xPortGetCoreID()));

    // ADC config — 12-bit, 11dB attenuation = 0-3.3V range
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    initMAX6675();

    CalConfig cfg = nvsSnapshot();
    if (cfg.feat_vss) {
        initPCNT();
        Serial.println("[SENSORS] VSS enabled");
    } else {
        Serial.println("[SENSORS] VSS disabled (feat_vss=false)");
    }
    if (!cfg.feat_egt)          Serial.println("[SENSORS] EGT disabled (feat_egt=false)");
    if (!cfg.feat_oil_pressure) Serial.println("[SENSORS] Oil pressure disabled (feat_oil_pressure=false)");
    wdtSubscribe();

    DashData merged      = {};
    uint32_t lastSpeedMs = millis();
    uint32_t lastEGTMs   = millis();

    for (;;) {
        uint32_t now = millis();
        cfg = nvsSnapshot();   // re-read each cycle so CLI changes take effect after reboot

        if (g_sim_active) {
            // Sim mode: inject g_sim_data straight to queue, skip all hardware.
            DashData simCopy = {};
            if (simMutex && xSemaphoreTake(simMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                simCopy = g_sim_data;
                xSemaphoreGive(simMutex);
            }
            simCopy.timestamp_ms = millis();
            // All consumers use xQueuePeek (never drain). Drain stale items here
            // so sim data reaches the front and consumers see it on next peek.
            DashData discard;
            while (xQueueReceive(dashDataQueue, &discard, 0) == pdTRUE) {}
            xQueueSend(dashDataQueue, &simCopy, 0);
            wdtFeed();
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // Seed from latest CAN data (both tasks on core 0, no mutex needed)
        merged = g_can_data;

        // ── Oil pressure ADC — every loop (50ms) ────────────
        if (cfg.feat_oil_pressure) {
            merged.oil_pressure_psi = readOilPressurePSI();
        } else {
            merged.oil_pressure_psi = 0.0f;
        }

        // ── EGT — every 200ms (MAX6675 conversion rate) ─────
        if (cfg.feat_egt && now - lastEGTMs >= 200) {
            merged.egt_celsius = readMAX6675();
            lastEGTMs = now;
        } else if (!cfg.feat_egt) {
            merged.egt_celsius = -1.0f;   // -1 = not fitted
        }

        // ── VSS speed — every 500ms ──────────────────────────
        uint32_t elapsed = now - lastSpeedMs;
        if (cfg.feat_vss && elapsed >= VSS_CALC_INTERVAL_MS) {
            int16_t count = 0;
            pcnt_get_counter_value(PCNT_UNIT_0, &count);
            pcnt_counter_clear(PCNT_UNIT_0);
            merged.vss_kmh = calcSpeedKMH(count, elapsed);
            lastSpeedMs = now;
        } else if (!cfg.feat_vss) {
            merged.vss_kmh = 0;
        }

        // ── Oil Level/Temp sensor — merge from task_pmm globals ──
        merged.oil_temp_c = g_pmm_oil_temp_c;
        merged.oil_level  = g_pmm_oil_level;

        merged.timestamp_ms = millis();

        // Drain stale items then push complete merged struct — keeps queue fresh every 50ms.
        DashData discard;
        while (xQueueReceive(dashDataQueue, &discard, 0) == pdTRUE) {}
        xQueueSend(dashDataQueue, &merged, 0);

        wdtFeed();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
