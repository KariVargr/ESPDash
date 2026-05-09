#include "task_can.h"
#include "../config.h"
#include "../shared_data.h"
#include "../sim_data.h"
#include "driver/twai.h"
#include "../task_wdt.h"
#include <Arduino.h>

// ============================================================
//  task_can.cpp
//  Receives EDC15P+ CAN frames, parses into DashData, pushes
//  to dashDataQueue every 10ms.
//
//  Source: Funktionsbeschreibung EDC15+ P127-PEA, Section 10
//
//  Frames parsed — byte positions defined in config.h:
//    CAN_ID_RPM_LOAD  0x280  Motor1  — RPM, load
//    CAN_ID_TEMPS     0x288  Motor2  — coolant temp (VAG encoded)
//    CAN_ID_BOOST     0x290          — MAP kPa
//    CAN_ID_MOTOR3    0x380  Motor3  — outside air temp (T_AUS) + glow preheat
//    CAN_ID_MOTOR5    0x480  Motor5  — MIL, cruise, glow lamp + MUX torque
//    CAN_ID_MOTOR6    0x488  Motor6  — desired / actual torque
//
//  NOT parsed here:
//    Oil temp  — PMM pulse device, handled in task_sensors
//    Speed     — we TRANSMIT speed to ECU via Kombi1 (task_cantx)
//    Battery   — not broadcast on a readable standard frame
// ============================================================

DashData g_can_data = {};

static uint8_t framesReceived = 0;
#define FRAME_RPM     (1 << 0)
#define FRAME_TEMPS   (1 << 1)
#define FRAME_BOOST   (1 << 2)
#define FRAME_TORQUE  (1 << 3)
#define FRAME_PREHEAT (1 << 4)
#define ALL_FRAMES    0x1F

// Engine max torque — read once from Motor5 MUX frame, then used for Nm scaling.
// Default 255 Nm gives a safe 1:1 mapping until the real value is received.
static uint16_t engineMaxNm = 255;
static bool     gotMaxNm    = false;

#define CAN_TIMEOUT_MS  500

// VAG temperature decode: °C = (raw - 48) / 0.75
// Clamp to avoid negative wrap on raw < 48
static inline int8_t vagTempDecode(uint8_t raw) {
    if (raw == 0x00 || raw == 0xFF) return 0;   // not fitted / error
    int16_t t = (int16_t)((raw - 48) * 4 / 3);
    return (int8_t)constrain(t, -40, 200);
}

// ------------------------------------------------------------
static bool initTWAI() {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)PIN_CAN_TX,
        (gpio_num_t)PIN_CAN_RX,
        TWAI_MODE_NORMAL
    );
    twai_timing_config_t  t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t  f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
        Serial.println("[CAN] Driver install failed");
        return false;
    }
    if (twai_start() != ESP_OK) {
        Serial.println("[CAN] Start failed");
        return false;
    }
    Serial.println("[CAN] TWAI started at 500 kbps");
    return true;
}

// ------------------------------------------------------------
static bool rxEnabled[5] = {};   // populated from CalConfig at task start

static void parseFrame(const twai_message_t& msg) {
    const uint8_t* d = msg.data;

    switch (msg.identifier) {

        case CAN_ID_RPM_LOAD:
            if (!rxEnabled[0]) break;
            if (msg.data_length_code < (CAN_BYTE_RPM_LO + 1)) break;
            g_can_data.rpm = ((uint16_t)d[CAN_BYTE_RPM_HI] << 8 | d[CAN_BYTE_RPM_LO]) / 4;
            framesReceived |= FRAME_RPM;
            break;

        case CAN_ID_TEMPS:
            if (!rxEnabled[1]) break;
            if (msg.data_length_code < (CAN_BYTE_COOLANT + 1)) break;
            g_can_data.coolant_temp_c = (uint8_t)vagTempDecode(d[CAN_BYTE_COOLANT]);
            framesReceived |= FRAME_TEMPS;
            break;

        case CAN_ID_BOOST:
            if (!rxEnabled[2]) break;
            if (msg.data_length_code < (CAN_BYTE_MAP + 1)) break;
            g_can_data.map_kpa = d[CAN_BYTE_MAP] * CAN_BOOST_MULTIPLIER;
            framesReceived |= FRAME_BOOST;
            break;

        case CAN_ID_MOTOR3:
            if (!rxEnabled[4]) break;
            if (msg.data_length_code < (CAN_BYTE_PREHEAT + 1)) break;
            g_can_data.preheat_on = (d[CAN_BYTE_PREHEAT] & CAN_BIT_PREHEAT) != 0;
            if (msg.data_length_code > CAN_BYTE_T_AUS)
                g_can_data.iat_c = vagTempDecode(d[CAN_BYTE_T_AUS]);
            framesReceived |= FRAME_PREHEAT;
            break;

        case CAN_ID_MOTOR5:
        case CAN_ID_MOTOR6:
            if (!rxEnabled[3]) break;
            if (msg.identifier == CAN_ID_MOTOR5) {
                if (msg.data_length_code < 1) break;
                // Byte 0: MUX packed — bits[1:0]=code, bits[7:2]=info
                {
                    uint8_t muxCode = d[CAN_BYTE_MUX] & CAN_MUX_CODE_MASK;
                    uint8_t muxInfo = d[CAN_BYTE_MUX] >> CAN_MUX_INFO_SHIFT;
                    if (muxCode == CAN_MUX_COD_MAXNM && !gotMaxNm && muxInfo != 0x00) {
                        engineMaxNm              = (uint16_t)muxInfo * CAN_MUX_MAXNM_SCALE;
                        gotMaxNm                 = true;
                        g_can_data.torque_max_nm = engineMaxNm;
                        Serial.printf("[CAN] Engine max torque: %u Nm\n", engineMaxNm);
                    }
                }
                // Byte 1: lamp status (S_LGAZ, S_LOBDII, etc.)
                if (msg.data_length_code > CAN_BYTE_LAMPS) {
                    g_can_data.glow_plug_on = (d[CAN_BYTE_LAMPS] & CAN_BIT_GLOWPLUG)   != 0;
                    g_can_data.mil_on       = (d[CAN_BYTE_LAMPS] & CAN_BIT_MIL_MOTOR5) != 0;
                }
                // Byte 6: S_GRA cruise lamp + S_MOTOR_TEXT MIL type
                if (msg.data_length_code > CAN_BYTE_STATUS6) {
                    g_can_data.cruise_on = (d[CAN_BYTE_STATUS6] & CAN_BIT_CRUISE_M5)      != 0;
                    g_can_data.mil_type  = (d[CAN_BYTE_STATUS6] >> CAN_SHIFT_MIL_TYPE) & 0x0F;
                }
            } else {
                if (msg.data_length_code < (CAN_BYTE_TORQUE_ACTUAL + 1)) break;
                if (d[CAN_BYTE_TORQUE_ACTUAL] != CAN_TORQUE_FAULT) {
                    g_can_data.torque_actual    = d[CAN_BYTE_TORQUE_ACTUAL];
                    g_can_data.torque_actual_nm = (d[CAN_BYTE_TORQUE_ACTUAL] / 255.0f) * engineMaxNm;
                }
                if (d[CAN_BYTE_TORQUE_DEMAND] != CAN_TORQUE_FAULT) {
                    g_can_data.torque_demand = d[CAN_BYTE_TORQUE_DEMAND];
                }
                framesReceived |= FRAME_TORQUE;
            }
            break;

        default:
            break;
    }
}

// ------------------------------------------------------------
void taskCAN(void* pvParameters) {
    Serial.println("[CAN] Task started on core " +
                   String(xPortGetCoreID()));

    // Load RX enable flags once at startup (feat flags need reboot to change)
    {
        CalConfig cfg = nvsSnapshot();
        rxEnabled[0] = cfg.feat_can_rpm;
        rxEnabled[1] = cfg.feat_can_temps;
        rxEnabled[2] = cfg.feat_can_boost;
        rxEnabled[3] = cfg.feat_can_torque;
        rxEnabled[4] = cfg.feat_can_preheat;

        bool anyRx = rxEnabled[0] || rxEnabled[1] || rxEnabled[2]
                  || rxEnabled[3] || rxEnabled[4];
        bool anyTx = cfg.feat_cantx_kombi1 || cfg.feat_cantx_kombi2;

        if (!anyRx && !anyTx) {
            Serial.println("[CAN] All CAN features disabled — TWAI not started");
            vTaskDelete(nullptr);
            return;
        }
        if (!anyRx) {
            Serial.println("[CAN] No RX frames enabled — TWAI started for TX only");
        }
    }

    if (!initTWAI()) {
        g_can_data.can_error_flags |= 0x01;
        vTaskDelete(nullptr);
        return;
    }

    twai_message_t rxMsg;
    uint32_t lastFrameMs = millis();

    wdtSubscribe();

    for (;;) {
        esp_err_t result = twai_receive(&rxMsg, pdMS_TO_TICKS(20));

        if (result == ESP_OK) {
            lastFrameMs = millis();
            g_can_data.can_error_flags &= ~0x02;
            parseFrame(rxMsg);
        }

        if (millis() - lastFrameMs > CAN_TIMEOUT_MS) {
            g_can_data.can_error_flags |= 0x02;
        }

        wdtFeed();
        // Queue push removed — task_sensors assembles complete DashData and owns the push.
    }
}
