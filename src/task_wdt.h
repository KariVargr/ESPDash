#pragma once
#include "esp_task_wdt.h"
#include "config.h"
#include "nvs_config.h"

// ============================================================
//  task_wdt.h — Task Watchdog Timer wrapper
//
//  In IDF 4.4 (Arduino ESP32 2.0.9) esp_task_wdt_init() takes:
//    uint32_t timeout_s — watchdog period
//    bool     panic     — true = reboot on trigger
//  There is no user-registered panic callback in this version.
//
//  Instead we hook into the Arduino esp_task_wdt panic path via
//  the __attribute__((weak)) override of esp_task_wdt_isr_user_handler.
//  This function is called in the TWDT ISR before the panic.
//
//  The hung task identity comes from pcTaskGetTaskName with the
//  handle stored when each task calls wdtSubscribe().
// ============================================================

// Shared task-handle array — defined in task_wdt.cpp
#define WDT_MAX_TASKS 8
extern TaskHandle_t _wdtHandles[WDT_MAX_TASKS];
extern int          _wdtCount;

// ── API ──────────────────────────────────────────────────────

inline void wdtInit() {
    esp_task_wdt_init(WDT_TIMEOUT_S, WDT_PANIC_ON_TIMEOUT);
}

inline void wdtSubscribe() {
    esp_task_wdt_add(nullptr);
    // Store handle for ISR crash logging
    if (_wdtCount < WDT_MAX_TASKS) {
        _wdtHandles[_wdtCount++] = xTaskGetCurrentTaskHandle();
    }
}

inline void wdtFeed() {
    esp_task_wdt_reset();
}

inline void wdtUnsubscribe() {
    esp_task_wdt_delete(nullptr);
}
