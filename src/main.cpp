#include <Arduino.h>
#include "config.h"
#include "shared_data.h"
#include "nvs_config.h"
#include "task_wdt.h"
#include "tasks/task_can.h"
#include "tasks/task_cantx.h"
#include "tasks/task_sensors.h"
#include "tasks/task_pmm.h"
#include "tasks/task_outputs.h"
#include "tasks/task_display.h"
#include "tasks/task_lights.h"
#include "tasks/task_cli.h"

// ============================================================
//  main.cpp
//  Initialises hardware buses, creates the FreeRTOS queue,
//  pins tasks to cores, then hands control to the scheduler.
//  No logic lives here — each task owns its own domain.
// ============================================================

// Queue definition (declared extern in shared_data.h)
QueueHandle_t dashDataQueue = nullptr;

// ------------------------------------------------------------
void setup() {
    Serial.begin(115200);
    Serial.println("[BOOT] ESPDASH starting...");

    // Load calibration from NVS flash (or write defaults on first boot)
    // Must happen before tasks start — they read calCfg at init
    nvsLoad();
    Serial.println("[BOOT] Calibration loaded");

    // Initialise task watchdog — must happen before tasks subscribe
    wdtInit();
    Serial.println("[BOOT] Watchdog armed (" +
                   String(WDT_TIMEOUT_S) + "s timeout)");

    // Create the inter-core queue before any task tries to use it
    dashDataQueue = xQueueCreate(DASH_QUEUE_DEPTH, sizeof(DashData));
    if (dashDataQueue == nullptr) {
        Serial.println("[FATAL] Queue creation failed — halting");
        while (true) { delay(1000); }
    }
    Serial.println("[BOOT] Queue created");

    // --------------------------------------------------------
    //  Core 0 — data acquisition tasks
    //  xTaskCreatePinnedToCore(func, name, stack, param, prio, handle, core)
    // --------------------------------------------------------
    xTaskCreatePinnedToCore(
        taskCAN,          "task_can",
        STACK_CAN,        nullptr,
        PRIORITY_CAN,     nullptr,
        0
    );

    xTaskCreatePinnedToCore(
        taskCANTX,        "task_cantx",
        STACK_CANTX,      nullptr,
        PRIORITY_CANTX,   nullptr,
        0
    );

    xTaskCreatePinnedToCore(
        taskSensors,      "task_sensors",
        STACK_SENSORS,    nullptr,
        PRIORITY_SENSORS, nullptr,
        0
    );

    xTaskCreatePinnedToCore(
        taskPMM,          "task_pmm",
        STACK_PMM,        nullptr,
        PRIORITY_PMM,     nullptr,
        0
    );

    xTaskCreatePinnedToCore(
        taskLights,       "task_lights",
        STACK_LIGHTS,     nullptr,
        PRIORITY_LIGHTS,  nullptr,
        0
    );

    // --------------------------------------------------------
    //  Core 1 — output tasks
    // --------------------------------------------------------
    xTaskCreatePinnedToCore(
        taskOutputs,        "task_outputs",
        STACK_OUTPUTS,      nullptr,
        PRIORITY_OUTPUTS,   nullptr,
        1
    );

    xTaskCreatePinnedToCore(
        taskDisplay,      "task_display",
        STACK_DISPLAY,    nullptr,
        PRIORITY_DISPLAY, nullptr,
        1
    );

    xTaskCreatePinnedToCore(
        taskCLI,          "task_cli",
        STACK_CLI,        nullptr,
        PRIORITY_CLI,     nullptr,
        1                 // core 1 — shares with display, lowest priority
    );

    Serial.println("[BOOT] All tasks created — scheduler running");
}

// ------------------------------------------------------------
//  loop() is intentionally empty.
//  All work is done in FreeRTOS tasks above.
//  Arduino's loop() runs on core 1 at idle priority — we leave
//  it empty rather than delete it to avoid confusion.
// ------------------------------------------------------------
void loop() {
    vTaskDelay(pdMS_TO_TICKS(10000));
}
