#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Task entry point — pinned to core 0 by main.cpp
// Transmits Kombi1 (0x320) and Kombi2 (0x420) frames to the EDC15P+
void taskCANTX(void* pvParameters);
