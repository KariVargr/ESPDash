#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Task entry point — pinned to core 1 by main.cpp
void taskGauges(void* pvParameters);
