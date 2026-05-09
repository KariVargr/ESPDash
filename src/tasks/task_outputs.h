#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// L293D generic output channels + tach — pinned to core 1 by main.cpp
// Channel functions configured via CLI: out ch<1-4> <func_id>
void taskOutputs(void* pvParameters);
