#pragma once
#include <Arduino.h>

// ================= CAU HINH CHAN GPIO (ESP32-S3 N16R8) =================
// Luu y: Tranh GPIO 26-37 vi dung cho Flash & Octal PSRAM
constexpr int I2C_SDA_PIN = 8;
constexpr int I2C_SCL_PIN = 9;
constexpr int VL53_XSHUT_L = 10;
constexpr int VL53_XSHUT_R = 11;
constexpr int LD2410_TX_PIN = 17;  // Noi vao RX cua LD2410B
constexpr int LD2410_RX_PIN = 18;  // Noi vao TX cua LD2410B
constexpr int BAT_ADC_PIN = 1;     // Cau phan ap 100k / 27k do pin 3S

// ================= DIA CHI I2C HAI MACH PCA9685 =================
constexpr uint8_t PCA_LEGS_ADDR = 0x40; // Mach #1 (mac dinh): 12 servo chan
constexpr uint8_t PCA_ARM_ADDR  = 0x41; // Mach #2 (han cau A0): 6 servo tay 6-DOF

// ================= THONG SO CO KHI & SERVO =================
constexpr float L1_MM = 80.0f;   // Chieu dai dui (Femur)
constexpr float L2_MM = 100.0f;  // Chieu dai cang (Tibia)
constexpr float STAND_Z_MM = -145.0f; // Chieu cao dung chuan

constexpr uint16_t SERVO_FREQ_HZ = 50;
constexpr uint16_t SERVO_MIN_US  = 500;   // Xung 0 deg (chinh theo servo thuc te)
constexpr uint16_t SERVO_MAX_US  = 2500;  // Xung 180 deg

// ================= HIEU CHUAN 12 SERVO CHAN =================
// Thu tu kenh PCA9685 #1 (0..11):
// FL: 0(Roll), 1(Pitch), 2(Knee) | FR: 3, 4, 5 | RL: 6, 7, 8 | RR: 9, 10, 11
// Chieu quay (+1 hoac -1): doi dau neu servo lap nguoc chieu (ben Trai vs ben Phai)
const int8_t LEG_DIR[12] = {
    +1, +1, +1,   // FL (Trai truoc)
    -1, -1, -1,   // FR (Phai truoc - lap doi xung)
    +1, +1, +1,   // RL (Trai sau)
    -1, -1, -1    // RR (Phai sau - lap doi xung)
};

// Goc trung tam (deg) khi servo o vi tri 0° hinh hoc (90° la giua hanh trinh 0..180)
const float LEG_ZERO_DEG[12] = {
    90.0f, 90.0f, 90.0f,
    90.0f, 90.0f, 90.0f,
    90.0f, 90.0f, 90.0f,
    90.0f, 90.0f, 90.0f
};

// Bu sai so lap horn bang tay (do) cho tung kenh
extern float legOffsetDeg[12];

// ================= WIFI ACCESS POINT =================
constexpr const char* WIFI_SSID = "ESP32-RobotDog";
constexpr const char* WIFI_PASS = "12345678";
