#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Task entry point — pinned to core 0 by main.cpp
// Decodes oil temp and oil level from 12V pulse sensor (Oil Level/Temp sensor)
void taskPMM(void* pvParameters);
