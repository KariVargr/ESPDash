#include "nvs_config.h"
#include <Arduino.h>
#include <Preferences.h>
#include "nvs.h"            // raw IDF NVS API for panic callback
#include "nvs_flash.h"
#include "esp_system.h"
#include "esp_heap_caps.h"

// ============================================================
//  nvs_config.cpp
//
//  Two NVS namespaces:
//    "espdash"  — CalConfig (calibration + thresholds)
//    "crash"    — CrashLog  (last watchdog/panic event)
//
//  nvsCrashSave() uses the raw nvs_ C API because it runs in
//  the watchdog panic callback (ISR context, no heap, no RTOS).
//  Everything else uses the Arduino Preferences wrapper.
// ============================================================

CalConfig         calCfg;
SemaphoreHandle_t calMutex = nullptr;

static Preferences prefs;

// NVS namespace/key constants
static const char* NS_CAL      = "espdash";
static const char* KEY_CFG     = "cfg";
static const char* KEY_CRC     = "crc";
static const char* NS_CRASH    = "crash";
static const char* KEY_LOG     = "log";
static const char* KEY_VALID   = "valid";

// ── CRC32 ────────────────────────────────────────────────────
static uint32_t crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFF;
    while (len--) {
        crc ^= *data++;
        for (int i = 0; i < 8; i++) {
            crc = (crc >> 1) ^ (0xEDB88320 & -(crc & 1));
        }
    }
    return ~crc;
}

// ── Internal write ───────────────────────────────────────────
static void writeCalToNVS() {
    uint32_t c = crc32((const uint8_t*)&calCfg, sizeof(CalConfig));
    prefs.begin(NS_CAL, false);
    prefs.putBytes(KEY_CFG, &calCfg, sizeof(CalConfig));
    prefs.putUInt(KEY_CRC, c);
    prefs.end();
    Serial.printf("[NVS] Saved CalConfig (%u bytes, CRC=0x%08X)\n",
                  sizeof(CalConfig), c);
}

// ── Read and print any stored crash log ─────────────────────
static void readCrashLog() {
    prefs.begin(NS_CRASH, true);
    bool valid = prefs.getBool(KEY_VALID, false);

    if (!valid) {
        prefs.end();
        Serial.println("[BOOT] No crash log stored");
        return;
    }

    CrashLog log;
    size_t got = prefs.getBytes(KEY_LOG, &log, sizeof(CrashLog));
    prefs.end();

    if (got != sizeof(CrashLog)) {
        Serial.println("[BOOT] Crash log corrupt — cleared");
    } else {
        // Verify CRC
        uint32_t expected = crc32((const uint8_t*)&log,
                                   sizeof(CrashLog) - sizeof(uint32_t));
        if (expected != log.crc) {
            Serial.println("[BOOT] Crash log CRC fail — cleared");
        } else {
            // Decode reset reason string
            const char* reasons[] = {
                "Unknown", "PowerOn", "ExtPin", "SW_reset",
                "Panic/WDT", "Int_WDT", "Task_WDT", "Deepsleep",
                "Brownout", "SDIO"
            };
            uint8_t ri = log.reset_reason < 10 ? log.reset_reason : 0;

            Serial.println("╔══════════════════════════════════════╗");
            Serial.println("║         CRASH LOG — LAST REBOOT       ║");
            Serial.println("╠══════════════════════════════════════╣");
            Serial.printf( "║  Reset reason : %-21s║\n", reasons[ri]);
            Serial.printf( "║  Hung task    : %-21s║\n", log.task_name);
            Serial.printf( "║  Uptime       : %02uh %02um %02us              ║\n",
                           log.uptime_s / 3600,
                           (log.uptime_s % 3600) / 60,
                           log.uptime_s % 60);
            Serial.printf( "║  Free heap    : %-6u bytes            ║\n",
                           log.free_heap);
            Serial.println("╚══════════════════════════════════════╝");
        }
    }

    // Clear the valid flag so it doesn't print again next boot
    prefs.begin(NS_CRASH, false);
    prefs.putBool(KEY_VALID, false);
    prefs.end();
}

// ── Public API ───────────────────────────────────────────────
void nvsLoad() {
    calMutex = xSemaphoreCreateMutex();
    if (!calMutex) {
        Serial.println("[NVS] Mutex create failed — using defaults");
        calCfg = CAL_DEFAULTS;
        return;
    }

    // Print any stored crash log first — most important boot info
    readCrashLog();

    // Load CalConfig
    prefs.begin(NS_CAL, true);
    size_t   storedSize = prefs.getBytesLength(KEY_CFG);
    uint32_t storedCRC  = prefs.getUInt(KEY_CRC, 0);
    bool     valid      = false;

    if (storedSize == sizeof(CalConfig)) {
        CalConfig tmp;
        prefs.getBytes(KEY_CFG, &tmp, sizeof(CalConfig));
        uint32_t computed = crc32((const uint8_t*)&tmp, sizeof(CalConfig));
        if (computed == storedCRC) {
            calCfg = tmp;
            valid  = true;
            Serial.printf("[NVS] CalConfig loaded (CRC=0x%08X)\n", storedCRC);
        } else {
            Serial.printf("[NVS] CRC mismatch stored=0x%08X computed=0x%08X\n",
                          storedCRC, computed);
        }
    } else if (storedSize == 0) {
        Serial.println("[NVS] First boot — writing defaults");
    } else {
        Serial.printf("[NVS] Size mismatch stored=%u expected=%u\n",
                      storedSize, sizeof(CalConfig));
    }
    prefs.end();

    if (!valid) {
        calCfg = CAL_DEFAULTS;
        writeCalToNVS();
    }
}

void nvsSave() {
    if (xSemaphoreTake(calMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        writeCalToNVS();
        xSemaphoreGive(calMutex);
    } else {
        Serial.println("[NVS] nvsSave: mutex timeout");
    }
}

void nvsReset() {
    if (xSemaphoreTake(calMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        calCfg = CAL_DEFAULTS;
        writeCalToNVS();
        Serial.println("[NVS] Reset to factory defaults");
        xSemaphoreGive(calMutex);
    }
}

CalConfig nvsSnapshot() {
    CalConfig snap;
    if (xSemaphoreTake(calMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        snap = calCfg;
        xSemaphoreGive(calMutex);
    } else {
        snap = CAL_DEFAULTS;
    }
    return snap;
}

// ── Crash save — ISR/panic context ───────────────────────────
// Called from the task watchdog panic hook BEFORE the reboot.
// Cannot use: Serial, malloc, FreeRTOS, Preferences, C++ objects.
// Can use:    raw nvs_ IDF API, esp_timer, esp_heap_caps.
// The NVS flash partition must already be initialised (it is,
// since nvsLoad() ran at boot via Preferences which calls
// nvs_flash_init() internally).
void IRAM_ATTR nvsCrashSave(const char* taskName) {
    CrashLog log = {};

    // Copy task name safely — taskName may be from pcTaskGetName()
    for (int i = 0; i < CRASH_TASK_NAME_LEN - 1 && taskName[i]; i++) {
        log.task_name[i] = taskName[i];
    }

    // Uptime in seconds from microsecond timer (no heap, no RTOS)
    log.uptime_s    = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    log.reset_reason = (uint8_t)esp_reset_reason();
    log.free_heap   = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_8BIT);

    // CRC over everything except the crc field itself
    log.crc = crc32((const uint8_t*)&log,
                     sizeof(CrashLog) - sizeof(uint32_t));

    // Write using raw nvs_ C API — safe in panic context
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NS_CRASH, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        nvs_set_blob(handle, KEY_LOG, &log, sizeof(CrashLog));
        nvs_set_u8(handle, KEY_VALID, 1);
        nvs_commit(handle);
        nvs_close(handle);
    }
    // If nvs_open fails there's nothing we can do — reboot proceeds
}
