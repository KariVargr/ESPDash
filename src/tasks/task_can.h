#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "../shared_data.h"

// Latest parsed CAN data — written by taskCAN (core 0), read by taskSensors (core 0).
// Both tasks are core-0 pinned so no mutex needed; struct copy is done at task switch points.
extern DashData g_can_data;

// Task entry point — pinned to core 0 by main.cpp
void taskCAN(void* pvParameters);
