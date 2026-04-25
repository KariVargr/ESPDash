#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Task entry point — pinned to core 0 by main.cpp
void taskSensors(void* pvParameters);
