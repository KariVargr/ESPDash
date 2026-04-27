#include "task_gauges.h"
#include "../config.h"
#include "../shared_data.h"
#include "../nvs_config.h"
#include "../task_wdt.h"
#include <Arduino.h>

// ============================================================
//  task_gauges.cpp
//  Drives the three physical gauges on core 1:
//
//  Coolant temp  — air-core, via trigger switch drive module
//                  PWM duty cycle maps temp °C to gauge deflection
//  Oil pressure  — air-core, via trigger switch drive module
//                  PWM duty cycle maps PSI to gauge deflection
//  RPM / Tach    — air-core, expects 5V square wave input
//                  RPM sourced from CAN 0x280 (EDC15P+ broadcast)
//                  LEDC outputs 3 pulses/rev square wave at 3.3V
//                  NPN transistor level-shifts to 5V for the gauge
//                  Formula: freq Hz = RPM × 3 / 60
//
//  Trigger switch modules accept 3.3V PWM and drive 12V coils.
//  Duty 0% = gauge pegged at zero, 100% = full deflection.
//  Calibration curves in CALIBRATION section below must be tuned
//  against your physical gauges with known reference values.
// ============================================================

// ------------------------------------------------------------
//  CALIBRATION
//  Map engineering values → PWM duty (0–1023, 10-bit)
//  These are starting points. Adjust by watching the gauges
//  with known inputs (e.g. known coolant temp from OBD reader).
// ------------------------------------------------------------

// All calibration values read from NVS via calCfg
static uint16_t coolantTempToDuty(uint8_t tempC) {
    CalConfig cfg = nvsSnapshot();
    tempC = constrain(tempC, cfg.coolant_min_c, cfg.coolant_max_c);
    return (uint16_t)map(tempC,
                         cfg.coolant_min_c,    cfg.coolant_max_c,
                         cfg.coolant_duty_min, cfg.coolant_duty_max);
}

static uint16_t oilPressureToDuty(float psi) {
    CalConfig cfg = nvsSnapshot();
    psi = constrain(psi, 0.0f, cfg.oil_psi_max);
    float t = (cfg.oil_psi_max > 0.0f) ? (psi / cfg.oil_psi_max) : 0.0f;
    return (uint16_t)(cfg.oil_duty_min + t * (cfg.oil_duty_max - cfg.oil_duty_min));
}

static uint32_t rpmToFreqHz(uint16_t rpm) {
    if (rpm == 0) return 0;
    CalConfig cfg = nvsSnapshot();
    return (uint32_t)rpm * cfg.tach_ppr / 60;
}

// ------------------------------------------------------------
//  LEDC tach output
// ------------------------------------------------------------
static void initTachLEDC() {
    ledcSetup(TACH_LEDC_CHANNEL, 100, TACH_LEDC_RES_BITS);
    ledcAttachPin(PIN_TACH_PWM, TACH_LEDC_CHANNEL);
    ledcWrite(TACH_LEDC_CHANNEL, 0);
    Serial.println("[GAUGES] LEDC tach initialised");
}

static void setTachRPM(uint16_t rpm) {
    uint32_t freq = rpmToFreqHz(rpm);
    if (freq == 0) {
        ledcWrite(TACH_LEDC_CHANNEL, 0);
        return;
    }
    // 50% duty for clean square wave
    uint16_t halfDuty = (1 << TACH_LEDC_RES_BITS) / 2;
    ledcChangeFrequency(TACH_LEDC_CHANNEL, freq, TACH_LEDC_RES_BITS);
    ledcWrite(TACH_LEDC_CHANNEL, halfDuty);
}

// ------------------------------------------------------------
//  Trigger module PWM outputs
// ------------------------------------------------------------
static void initGaugePWM() {
    // Use LEDC channels 1 and 2 for trigger modules
    // 490 Hz is a common frequency for these modules
    ledcSetup(1, 490, 10);
    ledcAttachPin(PIN_COOLANT_GAUGE, 1);
    ledcWrite(1, 0);

    ledcSetup(2, 490, 10);
    ledcAttachPin(PIN_OIL_GAUGE, 2);
    ledcWrite(2, 0);

    Serial.println("[GAUGES] Trigger module PWM initialised");
}

// ------------------------------------------------------------
//  Slew limiting — prevent needle snap on startup or bad data
//  Moves current value toward target by at most maxStep per call
// ------------------------------------------------------------
static uint16_t slew(uint16_t current, uint16_t target, uint16_t maxStep) {
    if (target > current) return (uint16_t)min((uint32_t)(current + maxStep), (uint32_t)target);
    if (target < current) return (current > maxStep) ?
                                  (uint16_t)(current - maxStep) : target;
    return current;
}

// ------------------------------------------------------------
void taskGauges(void* pvParameters) {
    Serial.println("[GAUGES] Task started on core " +
                   String(xPortGetCoreID()));

    initTachLEDC();
    initGaugePWM();
    wdtSubscribe();

    DashData data        = {};
    uint16_t coolantDuty = 0;
    uint16_t oilDuty     = 0;

    for (;;) {
        // Pull latest data from queue — don't block long
        if (xQueuePeek(dashDataQueue, &data, pdMS_TO_TICKS(20))
            == pdTRUE) {

            // Target duty values
            uint16_t targetCoolant = coolantTempToDuty(data.coolant_temp_c);
            uint16_t targetOil     = oilPressureToDuty(data.oil_pressure_psi);

            // Slew toward target (max 10 counts per 20ms = smooth sweep)
            coolantDuty = slew(coolantDuty, targetCoolant, 10);
            oilDuty     = slew(oilDuty,     targetOil,     10);

            ledcWrite(1, coolantDuty);
            ledcWrite(2, oilDuty);

            // Tach — update every cycle so frequency tracks RPM changes immediately
            setTachRPM(data.rpm);
        }

        wdtFeed();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
