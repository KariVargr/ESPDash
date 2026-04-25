#include "task_wdt.h"

// ============================================================
//  task_wdt.cpp
//  Defines the WDT ISR handler and shared task-handle array.
//  Everything declared extern in task_wdt.h lives here so
//  there is exactly one definition across all translation units.
// ============================================================

TaskHandle_t _wdtHandles[WDT_MAX_TASKS] = {};
int          _wdtCount  = 0;

extern "C" void IRAM_ATTR esp_task_wdt_isr_user_handler(void) {
    const char* name = "unknown";
    for (int i = 0; i < _wdtCount && i < WDT_MAX_TASKS; i++) {
        if (_wdtHandles[i] != nullptr) {
            name = pcTaskGetName(_wdtHandles[i]);
            break;
        }
    }
    nvsCrashSave(name);
}
