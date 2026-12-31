#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include "config.h"

// ================= CAM BIEN VL53L1X (I2C) & RADAR LD2410B (UART) =================
extern VL53L1X tofLeft;
extern VL53L1X tofRight;

struct SensorState {
    uint16_t distLeftMm  = 2000;
    uint16_t distRightMm = 2000;
    bool tofLeftOk  = false;
    bool tofRightOk = false;

    bool humanDetected = false;
    uint16_t humanDistCm = 0;
};

inline SensorState sensors;

inline void initSensors() {
    pinMode(VL53_XSHUT_L, OUTPUT);
    pinMode(VL53_XSHUT_R, OUTPUT);
    digitalWrite(VL53_XSHUT_L, LOW);
    digitalWrite(VL53_XSHUT_R, LOW);
    delay(20);

    // 1. Bat con Trai -> doi dia chi I2C sang 0x30
    digitalWrite(VL53_XSHUT_L, HIGH);
    delay(20);
    tofLeft.setTimeout(50);
    if (tofLeft.init()) {
        tofLeft.setAddress(0x30);
        tofLeft.setDistanceMode(VL53L1X::Medium);
        tofLeft.setMeasurementTimingBudget(33000);
        tofLeft.startContinuous(40);
        sensors.tofLeftOk = true;
    }

    // 2. Bat con Phai -> giu nguyen dia chi mac dinh 0x29
    digitalWrite(VL53_XSHUT_R, HIGH);
    delay(20);
    tofRight.setTimeout(50);
    if (tofRight.init()) {
        tofRight.setDistanceMode(VL53L1X::Medium);
        tofRight.setMeasurementTimingBudget(33000);
        tofRight.startContinuous(40);
        sensors.tofRightOk = true;
    }

    // 3. Khoi tao Radar LD2410B qua UART1 (256000 baud)
    Serial1.begin(256000, SERIAL_8N1, LD2410_RX_PIN, LD2410_TX_PIN);
}

// Doc khung du lieu chuan cua LD2410B (Header: F4 F3 F2 F1 ... Tail: F8 F7 F6 F5)
inline void pollLD2410B() {
    static uint8_t buf[64];
    static uint8_t idx = 0;

    while (Serial1.available()) {
        uint8_t b = (uint8_t)Serial1.read();
        if (idx < sizeof(buf)) {
            buf[idx++] = b;
        } else {
            idx = 0;
        }
        // Kiem tra duoi khung 4 byte F8 F7 F6 F5
        if (idx >= 23 && buf[idx - 4] == 0xF8 && buf[idx - 3] == 0xF7 &&
            buf[idx - 2] == 0xF6 && buf[idx - 1] == 0xF5) {
            // Tim header F4 F3 F2 F1
            for (int i = 0; i <= idx - 23; ++i) {
                if (buf[i] == 0xF4 && buf[i + 1] == 0xF3 &&
                    buf[i + 2] == 0xF2 && buf[i + 3] == 0xF1) {
                    uint8_t targetState = buf[i + 8]; // 0: Khong co nguoi, 1..3: Co nguoi
                    uint16_t distCm = (uint16_t)buf[i + 15] | ((uint16_t)buf[i + 16] << 8);
                    sensors.humanDetected = (targetState > 0);
                    sensors.humanDistCm   = distCm;
                    break;
                }
            }
            idx = 0;
        }
    }
}

inline void updateSensors() {
    if (sensors.tofLeftOk && tofLeft.dataReady()) {
        sensors.distLeftMm = tofLeft.read(false);
    }
    if (sensors.tofRightOk && tofRight.dataReady()) {
        sensors.distRightMm = tofRight.read(false);
    }
    pollLD2410B();
}
