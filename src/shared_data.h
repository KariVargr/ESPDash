#pragma once
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// ============================================================
//  shared_data.h
//  Single struct crossing core 0 → core 1 boundary.
//  Core 0 tasks populate and push to dashDataQueue.
//  Core 1 tasks pop and drive outputs.
//
//  Data sources:
//    CAN RX (task_can)     — rpm, coolant_temp_c, iat_c,
//                            map_kpa, mil_on, cruise_on
//    Sensors (task_sensors) — oil_pressure_psi, egt_celsius,
//                             vss_kmh, oil_temp_c (from PMM)
//    CAN TX (task_cantx)   — consumes vss_kmh, oil_temp_c,
//                             iat_c to build Kombi1/2 frames
// ============================================================

struct DashData {
    // --- From EDC15P+ CAN RX ---
    uint16_t  rpm;              // 0–8000 RPM (Motor1 0x280)
    uint8_t   coolant_temp_c;   // degrees C  (Motor2 0x288 byte 1)
    int8_t    iat_c;            // outside air temp °C (Motor3 0x380 byte 1, T_AUS — anmLTF)
    uint16_t  map_kpa;          // manifold absolute pressure kPa (0x290)
    bool      mil_on;           // MIL lamp active (0x480 Motor5 byte 1 bit 3)
    uint8_t   mil_type;         // MIL fault category (0x480 byte 6 bits 4-7): 0=none 1=Engine 2=Emissions 3=TooFast
    bool      cruise_on;        // cruise control active (0x480 Motor5 byte 6 bit 2)
    bool      preheat_on;       // VGL_B: glow plug preheat needed (0x380 byte 0 bit 0, RCOS gsmGLUEH)
    bool      glow_plug_on;     // cylinder glow plug dash indicator (0x480 Motor5 byte 1 bit 1)
    uint8_t   torque_actual;    // actual engine torque 0-100% (Motor6 0x488 byte 2)
    uint8_t   torque_demand;    // driver demand torque 0-100% (Motor6 0x488 byte 1)
    float     torque_actual_nm; // actual torque in Nm (scaled by torque_max_nm)
    uint16_t  torque_max_nm;    // engine max torque Nm from Motor5 MUX frame

    // --- From physical sensors (task_sensors) ---
    float     oil_pressure_psi;  // PSI from ADC ch assigned ADC_FUNC_OIL_PRESS
    float     boost_psi;         // PSI from ADC ch assigned ADC_FUNC_BOOST
    float     fuel_pressure_psi; // PSI from ADC ch assigned ADC_FUNC_FUEL_PRESS
    uint8_t   fuel_level_pct;    // 0-100% from ADC ch assigned ADC_FUNC_FUEL_LEVEL
    float     egt_celsius;       // exhaust gas temp from MAX6675 (SPI)
    uint16_t  vss_kmh;           // vehicle speed from 4PPM VSS (PCNT)
    uint8_t   oil_temp_c;        // oil temp from 12V Oil Level/Temp sensor
    uint8_t   oil_level;         // oil level from 12V Oil Level/Temp sensor

    // --- Meta ---
    uint32_t  timestamp_ms;     // millis() when struct was last updated
    uint8_t   can_error_flags;  // bit 0: TWAI init fail, bit 1: bus timeout
};

// Queue handle — defined in main.cpp
extern QueueHandle_t dashDataQueue;

// Oil Level/Temp sensor globals — written by task_pmm ISR, read by task_sensors
// volatile because written from high-priority task, read from another
// uint8_t writes are atomic on ESP32 — no mutex needed for single-byte
// oil_temp_c: 0 = invalid/signal lost, else (°C + 40) offset encoded
// oil_level:  0 = invalid/signal lost, else 0–100 %
extern volatile uint8_t g_pmm_oil_temp_c;
extern volatile uint8_t g_pmm_oil_level;
