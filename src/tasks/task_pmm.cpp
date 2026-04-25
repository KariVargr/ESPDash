#include "task_pmm.h"
#include "../config.h"
#include "../shared_data.h"
#include "../nvs_config.h"
#include "driver/gpio.h"
#include "../task_wdt.h"
#include <Arduino.h>

// ============================================================
//  task_pmm.cpp
//  Decodes the 12V PMM oil temp + level pulse protocol.
//  Signal is conditioned to 3.3V via 10k/20k resistor divider
//  on GPIO 36 (input-only, no internal pull-up).
//
//  Protocol (T_Signal = 1000ms repeat cycle):
//
//  ──┐10ms├──────920ms────┐22ms├─T_Temp─┐22ms├─T_Lvl─┐68ms├──1142ms──┐...
//    │    │               │    │         │    │        │    │           │
//  START  GAP            T1 window      T2 window     T3    IDLE       START
//
//  Decoding strategy — interrupt on both edges, measure widths:
//    1. Detect START:  HIGH pulse 8–12ms
//    2. Wait for T1:   next HIGH pulse after 22ms LOW offset
//                      width_us in range [0, PMM_USABLE_US]
//                      temp_fraction = width_us / PMM_USABLE_US
//    3. Wait for T2:   same structure as T1
//                      level_fraction = width_us / PMM_USABLE_US
//    4. Detect T3:     HIGH pulse > 60ms — confirms frame valid
//    5. Publish to dashDataQueue on next cycle
//
//  State machine runs in ISR to capture edge timestamps,
//  heavy processing done in the task.
// ============================================================

// ── State machine ────────────────────────────────────────────
enum PmmState {
    PMM_IDLE,
    PMM_IN_START,
    PMM_WAIT_T1,
    PMM_IN_T1,
    PMM_WAIT_T2,
    PMM_IN_T2,
    PMM_IN_T3,
    PMM_FRAME_DONE
};

// Shared between ISR and task — volatile
static volatile PmmState    pmmState     = PMM_IDLE;
static volatile uint32_t    edgeTimeUs   = 0;        // last edge timestamp
static volatile uint32_t    risingUs     = 0;        // current pulse start
static volatile uint32_t    t1WidthUs    = 0;        // T1 pulse width
static volatile uint32_t    t2WidthUs    = 0;        // T2 pulse width
static volatile bool        frameReady   = false;    // set when T3 confirmed

// Task handle for direct-to-task notification from ISR
static TaskHandle_t pmmTaskHandle = nullptr;

// ── GPIO ISR ─────────────────────────────────────────────────
static void IRAM_ATTR pmmISR(void* arg) {
    uint32_t now    = (uint32_t)(esp_timer_get_time());  // microseconds
    int      level  = gpio_get_level((gpio_num_t)PIN_PMM_SIGNAL);

    if (level == 1) {
        // Rising edge — record start time
        risingUs = now;

        // If we were waiting for a data pulse, advance state
        switch (pmmState) {
            case PMM_WAIT_T1: pmmState = PMM_IN_T1;  break;
            case PMM_WAIT_T2: pmmState = PMM_IN_T2;  break;
            case PMM_IDLE:
            case PMM_FRAME_DONE:
                pmmState = PMM_IN_START;
                break;
            default: break;
        }

    } else {
        // Falling edge — measure the HIGH pulse that just ended
        uint32_t width = now - risingUs;

        switch (pmmState) {

            case PMM_IN_START:
                if (width >= PMM_START_MIN_US && width <= PMM_START_MAX_US) {
                    // Valid start pulse — begin frame
                    pmmState  = PMM_WAIT_T1;
                    frameReady = false;
                } else {
                    pmmState = PMM_IDLE;    // wrong width, resync
                }
                break;

            case PMM_IN_T1:
                // Clamp to usable range
                if (width > PMM_USABLE_US) width = PMM_USABLE_US;
                t1WidthUs = width;
                pmmState  = PMM_WAIT_T2;
                break;

            case PMM_IN_T2:
                if (width > PMM_USABLE_US) width = PMM_USABLE_US;
                t2WidthUs = width;
                pmmState  = PMM_IN_T3;
                break;

            case PMM_IN_T3:
                if (width >= PMM_T3_MIN_US) {
                    // T3 confirmed — frame is valid
                    frameReady = true;
                    pmmState   = PMM_FRAME_DONE;

                    // Wake the task to process values
                    BaseType_t woken = pdFALSE;
                    if (pmmTaskHandle) {
                        vTaskNotifyGiveFromISR(pmmTaskHandle, &woken);
                        portYIELD_FROM_ISR(woken);
                    }
                } else {
                    pmmState = PMM_IDLE;    // T3 too short, reject frame
                }
                break;

            default:
                break;
        }
    }

    edgeTimeUs = now;
}

// ── Value decoding ───────────────────────────────────────────
// Convert T1 pulse width to temperature in °C
// fraction = width / usable_range, mapped to configured temp range
static int8_t decodeTemp(uint32_t widthUs) {
    CalConfig calSnap = nvsSnapshot();
    float fraction = (float)widthUs / (float)PMM_USABLE_US;
    fraction = constrain(fraction, 0.0f, 1.0f);
    float tempC = calSnap.oil_lt_temp_min_c +
                  fraction * (float)(calSnap.oil_lt_temp_max_c - calSnap.oil_lt_temp_min_c);
    return (int8_t)constrain(tempC, -128.0f, 127.0f);
}

// Convert T2 pulse width to oil level percentage 0–100%
static uint8_t decodeLevel(uint32_t widthUs) {
    float fraction = (float)widthUs / (float)PMM_USABLE_US;
    fraction = constrain(fraction, 0.0f, 1.0f);
    return (uint8_t)(fraction * 100.0f);
}

// ── Task entry point ─────────────────────────────────────────
void taskPMM(void* pvParameters) {
    Serial.println("[OIL_LT] Task started on core " +
                   String(xPortGetCoreID()));

    // Store task handle so ISR can notify us
    pmmTaskHandle = xTaskGetCurrentTaskHandle();

    // Configure GPIO 36 — input only, no pull (signal has its own divider)
    gpio_config_t cfg = {};
    cfg.pin_bit_mask   = (1ULL << PIN_PMM_SIGNAL);
    cfg.mode           = GPIO_MODE_INPUT;
    cfg.pull_up_en     = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en   = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type      = GPIO_INTR_ANYEDGE;
    if (gpio_config(&cfg) != ESP_OK) {
        Serial.println("[OIL_LT] gpio_config failed — task aborted");
        vTaskDelete(nullptr);
        return;
    }

    // Install ISR service and attach handler
    CalConfig calSnap = nvsSnapshot();
    if (!calSnap.feat_oil_lt) {
        Serial.println("[OIL_LT] Disabled (feat_oil_lt=false) â task parked");
        g_pmm_oil_temp_c = 0;
        g_pmm_oil_level  = 0;
        wdtSubscribe();
        for (;;) vTaskDelay(pdMS_TO_TICKS(5000));
    }

    gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    gpio_isr_handler_add((gpio_num_t)PIN_PMM_SIGNAL, pmmISR, nullptr);
    wdtSubscribe();

    Serial.println("[OIL_LT] ISR attached on GPIO " + String(PIN_PMM_SIGNAL));

    DashData data = {};  // unused after queue redesign — kept for future use
    uint32_t lastValidMs  = millis();
    bool     signalLost   = false;

    for (;;) {
        // Block until ISR notifies us of a complete frame (or 1.5s timeout)
        wdtFeed();
        uint32_t notified = ulTaskNotifyTake(pdTRUE,
                                pdMS_TO_TICKS(1500));

        if (notified && frameReady) {
            // Capture ISR values atomically
            portDISABLE_INTERRUPTS();
            uint32_t w1 = t1WidthUs;
            uint32_t w2 = t2WidthUs;
            frameReady  = false;
            portENABLE_INTERRUPTS();

            // Decode
            int8_t  tempC = decodeTemp(w1);
            uint8_t level = decodeLevel(w2);

#if PMM_DEBUG
            Serial.printf("[OIL_LT] T1=%uus → %d°C   T2=%uus → %u%%\n",
                          w1, tempC, w2, level);
#endif

            // Write PMM results into shared variables (declared in shared_data.h).
            // Clamp encoded value to [1,255]: 0 is reserved as the "invalid" sentinel.
            g_pmm_oil_temp_c = (uint8_t)constrain((int)tempC + 40, 1, 255);
            g_pmm_oil_level  = level;

            lastValidMs = millis();
            signalLost  = false;

        } else {
            // Timeout — no frame received in 1.5s
            if (!signalLost) {
                Serial.println("[OIL_LT] Signal lost — oil temp/level unavailable");
                signalLost = true;
            }
            g_pmm_oil_temp_c = 0;   // 0 = not valid → Kombi2 sends 0xFF (fault)
            g_pmm_oil_level  = 0;
        }
    }
}
