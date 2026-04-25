#include "task_lights.h"
#include "../config.h"
#include "../shared_data.h"
#include "../nvs_config.h"
#include "../task_wdt.h"
#include <Arduino.h>

// ============================================================
//  task_lights.cpp
//  Controls MIL and cruise indicator lights via PC817
//  optocouplers. GPIO HIGH energises the optocoupler LED,
//  which pulls the 12V indicator circuit to ground (active).
//
//  MIL blink: when mil_on is true, blinks at 1Hz per OBD norm.
//  Cruise:    solid on when cruise_on is true.
//
//  Also monitors oil pressure and coolant temp thresholds
//  and can flash the MIL for local fault conditions.
// ============================================================

// Warning thresholds — read from NVS calCfg at runtime

// ------------------------------------------------------------
void taskLights(void* pvParameters) {
    Serial.println("[LIGHTS] Task started on core " +
                   String(xPortGetCoreID()));

    pinMode(PIN_MIL_LIGHT,    OUTPUT);
    pinMode(PIN_CRUISE_LIGHT, OUTPUT);
    digitalWrite(PIN_MIL_LIGHT,    LOW);
    digitalWrite(PIN_CRUISE_LIGHT, LOW);

    // Startup test — flash both lights for 1 second
    digitalWrite(PIN_MIL_LIGHT,    HIGH);
    digitalWrite(PIN_CRUISE_LIGHT, HIGH);
    vTaskDelay(pdMS_TO_TICKS(1000));
    digitalWrite(PIN_MIL_LIGHT,    LOW);
    digitalWrite(PIN_CRUISE_LIGHT, LOW);
    wdtSubscribe();

    DashData data       = {};
    bool     milState   = false;
    uint32_t lastBlinkMs = millis();
    const uint32_t BLINK_INTERVAL_MS = 500; // 1Hz blink = 500ms on/off

    for (;;) {
        if (xQueuePeek(dashDataQueue, &data, pdMS_TO_TICKS(25))
            == pdTRUE) {

            // --- Cruise light — solid on/off ---
            digitalWrite(PIN_CRUISE_LIGHT, data.cruise_on ? HIGH : LOW);

            // --- MIL light ---
            // True MIL from ECU, OR local warnings
            CalConfig cfg = nvsSnapshot();
            bool milActive = data.mil_on
                || (data.oil_pressure_psi < cfg.oil_pressure_low_psi
                    && data.oil_pressure_psi > 0.5f)  // ignore sensor-off
                || (data.coolant_temp_c > cfg.coolant_high_c);

            if (milActive) {
                // 1Hz blink
                if (millis() - lastBlinkMs >= BLINK_INTERVAL_MS) {
                    milState     = !milState;
                    lastBlinkMs  = millis();
                    digitalWrite(PIN_MIL_LIGHT, milState ? HIGH : LOW);
                }
            } else {
                // MIL off — ensure pin is low and state is reset
                if (milState) {
                    milState = false;
                    digitalWrite(PIN_MIL_LIGHT, LOW);
                }
            }

            // CAN bus error — rapid blink MIL (4Hz)
            if (data.can_error_flags & 0x02) {
                // Override blink interval to 125ms
                if (millis() - lastBlinkMs >= 125) {
                    milState    = !milState;
                    lastBlinkMs = millis();
                    digitalWrite(PIN_MIL_LIGHT, milState ? HIGH : LOW);
                }
            }
        }

        wdtFeed();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
