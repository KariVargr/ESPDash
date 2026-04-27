#pragma once
#include "shared_data.h"
#include "freertos/semphr.h"

// ============================================================
//  sim_data.h
//  CLI simulation mode — inject synthetic DashData to bypass
//  all hardware (CAN, ADC, SPI, PCNT, PMM) for bench testing.
//
//  Enable:  "sim on"  via serial CLI
//  Disable: "sim off" via serial CLI
//
//  Defined in task_cli.cpp.
// ============================================================

extern volatile bool     g_sim_active;  // true = CAN/sensor tasks bypass hw
extern DashData          g_sim_data;    // injected values (written by CLI, read by task_sensors)
extern SemaphoreHandle_t simMutex;      // protects g_sim_data across cores
