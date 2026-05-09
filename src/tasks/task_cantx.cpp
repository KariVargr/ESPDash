#include "task_cantx.h"
#include "../config.h"
#include "../shared_data.h"
#include "driver/twai.h"
#include "../task_wdt.h"
#include <Arduino.h>

// ============================================================
//  task_cantx.cpp
//  Transmits Kombi1 (0x320) and Kombi2 (0x420) to EDC15P+.
//
//  Source: Funktionsbeschreibung EDC15+ P127-PEA, Sections
//          10.8.17 (Kombi1) and 10.8.18 (Kombi2)
//
//  Kombi1  0x320  every 20ms   — vehicle speed (V_AKT_KO1)
//  Kombi2  0x420  every 200ms  — oil temp (T_OTF_KO2) +
//                                outside temp (T_UTF_gef)
//
//  V_AKT_KO1 is a 15-bit field starting at bit address 25
//  (bit 1 of byte 3, spanning all of byte 4):
//    raw = speedKMH * 100   (resolution 0.01 km/h/bit)
//    low 7 bits  → byte 3 bits 1–7
//    high 8 bits → byte 4 bits 0–7
//    byte 3 bit 0 = Q_V (signal quality) — we always send 0
//    error: 0xFF in byte 4 = sensor fault
//
//  Temperature encoding (VAG xcdUMRT type, confirmed from doc):
//    raw = (°C * 0.75) + 48
//    0x00 and 0xFF both trigger ECU fault — set S_xxx=1 when sensor absent
// ============================================================

// ── Kombi1: vehicle speed ───────────────────────────────────
static void sendKombi1(uint16_t speedKMH, bool glowPlugOn) {
    uint16_t raw = (uint16_t)(speedKMH * 100);

    // V_AKT_KO1 is 15 bits at bit address 25:
    //   bit25 = byte3 bit1, bit26 = byte3 bit2 ... bit31 = byte3 bit7
    //   bit32 = byte4 bit0, bit33 = byte4 bit1 ... bit39 = byte4 bit7
    // So: raw[6:0]  → byte3[7:1]  (7 low bits, shifted left 1)
    //     raw[14:7] → byte4[7:0]  (8 high bits)
    uint8_t byte3 = (uint8_t)((raw & 0x7F) << 1);   // Q_V=0, low 7 bits
    uint8_t byte4 = (uint8_t)((raw >> 7) & 0xFF);   // high 8 bits

    twai_message_t msg = {};
    msg.identifier       = CAN_TX_KOMBI1;
    msg.data_length_code = 8;
    msg.extd             = 0;
    msg.rtr              = 0;

    msg.data[0] = glowPlugOn ? 0x80 : 0x00;  // L_VGL bit 7: glow plug lamp echo
    msg.data[1] = 0x00;    // status byte: no brake info
    msg.data[2] = 0x00;    // IN_TANK / S_TANK — not fitted
    msg.data[3] = byte3;   // Q_V + V_AKT_KO1 low 7 bits
    msg.data[4] = byte4;   // V_AKT_KO1 high 8 bits
    msg.data[5] = 0x00;    // V_DISP low + blinkers
    msg.data[6] = 0x00;    // V_DISP high
    msg.data[7] = 0x00;    // free

    twai_transmit(&msg, pdMS_TO_TICKS(5));
}

// ── Kombi2: temperatures ────────────────────────────────────
static void sendKombi2(uint8_t oilTempC, int8_t outsideTempC,
                       bool oilFault, bool outsideFault) {
    // Status byte: set fault bits if sensors are bad
    uint8_t status = 0x04;              // S_WTF always set — not providing coolant, ECU uses own sensor
    if (outsideFault) status |= 0x01;   // S_UTF
    if (oilFault)     status |= 0x02;   // S_OTF

    uint8_t tUtf = outsideFault ? VAG_TEMP_ERROR :
                   VAG_TEMP_ENCODE(outsideTempC);
    uint8_t tOtf = oilFault    ? VAG_TEMP_ERROR :
                   VAG_TEMP_ENCODE(oilTempC);

    twai_message_t msg = {};
    msg.identifier       = CAN_TX_KOMBI2;
    msg.data_length_code = 8;
    msg.extd             = 0;
    msg.rtr              = 0;

    msg.data[0] = status;              // S_UTF, S_OTF, S_WTF flags
    msg.data[1] = tUtf;               // T_UTF_gef (filtered outside temp)
    msg.data[2] = tUtf;               // T_UTF_ugf (unfiltered, same value)
    msg.data[3] = tOtf;               // T_OTF_KO2 (oil temp)
    msg.data[4] = VAG_TEMP_NOT_FITTED; // T_WTF — not sending coolant via CAN
    msg.data[5] = 0x00;               // Klemme_58d
    msg.data[6] = 0x00;               // Klemme_58s
    msg.data[7] = 0x00;               // free

    twai_transmit(&msg, pdMS_TO_TICKS(5));
}

// ── Task ─────────────────────────────────────────────────────
void taskCANTX(void* pvParameters) {
    Serial.println("[CANTX] Task started on core " +
                   String(xPortGetCoreID()));

    DashData data        = {};
    uint32_t lastKombi1  = millis();
    uint32_t lastKombi2  = millis();

    wdtSubscribe();

    for (;;) {
        uint32_t now = millis();

        // Latest data — non-blocking peek
        xQueuePeek(dashDataQueue, &data, 0);

        // ── Kombi1 every 20ms ───────────────────────────────
        if (now - lastKombi1 >= CAN_TX_KOMBI1_MS) {
            sendKombi1(data.vss_kmh, data.glow_plug_on);
            lastKombi1 = now;
        }

        // ── Kombi2 every 200ms ──────────────────────────────
        if (now - lastKombi2 >= CAN_TX_KOMBI2_MS) {
            // Oil temp from Oil Level/Temp sensor (not from EDC CAN)
            // oil_temp_c is populated by task_sensors from oil level/temp sensor
            // T_AUS from Motor3 (0x380 byte 1) — outside air temperature
            bool oilFault     = (data.oil_temp_c == 0);   // 0 = not yet valid
            bool outsideFault = (data.iat_c == 0);

            sendKombi2(data.oil_temp_c, data.iat_c,
                       oilFault, outsideFault);

            //Serial.printf("[CANTX] K1 speed:%ukm/h  K2 oil:%u°C(%s) "
            //              "outside(IAT):%u°C(%s)\n",
            //              data.vss_kmh,
            //              data.oil_temp_c, oilFault    ? "FAULT" : "ok",
            //              data.iat_c,      outsideFault ? "FAULT" : "ok");

            lastKombi2 = now;
        }

        wdtFeed();
        vTaskDelay(pdMS_TO_TICKS(10));   // 100Hz loop covers both cadences
    }
}
