#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Task entry point — pinned to core 1 by main.cpp
// Runs a serial command interface over USB at 115200 baud.
// Does NOT subscribe to the watchdog — CLI is optional/diagnostic.
void taskCLI(void* pvParameters);
