#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Task entry point — pinned to core 1 by main.cpp
void taskDisplay(void* pvParameters);

// Sensor IDs for panel assignment (stored in CalConfig.s1a/b/c, s2a/b/c)
enum SensorID : uint8_t {
    SENS_EGT    = 0,
    SENS_OILT   = 1,
    SENS_BOOST  = 2,
    SENS_IAT    = 3,
    SENS_RPM    = 4,
    SENS_TORQUE = 5,
    SENS_OILLVL = 6,
    SENS_OILPRS = 7,
    SENS_COUNT  = 8
};

// Layout modes per OLED screen (stored in CalConfig.s1_layout, s2_layout)
enum LayoutMode : uint8_t {
    LAYOUT_DOUBLE = 0,   // equal split, vertical labels
    LAYOUT_SINGLE = 1,   // full width, max number size
    LAYOUT_WIDE   = 2,   // 2:1 split, choose dominant side
    LAYOUT_TRIPLE = 3    // 3 sensors, top labels
};
