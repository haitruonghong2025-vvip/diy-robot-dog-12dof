#pragma once
#include <Arduino.h>

// ================= CHUOI HANH DONG TAY GAP 6-DOF =================
// Thu tu kenh PCA9685 #2 (0x41): Base, Shoulder, Elbow, WristPitch, WristRoll, Gripper
struct ArmPose {
    float j[6];
};

constexpr ArmPose ARM_POSE_HOME  = {{90, 140, 150, 90, 90, 40}};  // Thu gon tren lung
constexpr ArmPose ARM_POSE_REACH = {{90,  55,  70, 60, 90, 35}};  // Vuon ra truoc mo kep
constexpr ArmPose ARM_POSE_GRAB  = {{90,  55,  70, 60, 90, 115}}; // Dong kep vat
constexpr ArmPose ARM_POSE_LIFT  = {{90, 120, 110, 80, 90, 115}}; // Nang vat len cao

enum PickStage {
    PICK_IDLE = 0,
    PICK_REACH,
    PICK_GRAB,
    PICK_LIFT,
    PICK_HOME
};

struct ArmController {
    float current[6] = {90, 140, 150, 90, 90, 40};
    float target[6]  = {90, 140, 150, 90, 90, 40};
    PickStage stage  = PICK_IDLE;
    uint32_t stageStartMs = 0;

    void setTarget(const ArmPose& p) {
        for (int i = 0; i < 6; ++i) target[i] = p.j[i];
    }

    void startPickSequence() {
        stage = PICK_REACH;
        stageStartMs = millis();
        setTarget(ARM_POSE_REACH);
    }

    // Cap nhat chuyen dong muot (moi 20 ms) va chay chuoi gap do tu dong
    void update(float maxStepDeg = 2.0f) {
        uint32_t now = millis();
        if (stage == PICK_REACH && now - stageStartMs > 1200) {
            stage = PICK_GRAB; stageStartMs = now; setTarget(ARM_POSE_GRAB);
        } else if (stage == PICK_GRAB && now - stageStartMs > 800) {
            stage = PICK_LIFT; stageStartMs = now; setTarget(ARM_POSE_LIFT);
        } else if (stage == PICK_LIFT && now - stageStartMs > 1200) {
            stage = PICK_IDLE; // Giu vat tren cao
        }

        for (int i = 0; i < 6; ++i) {
            float diff = target[i] - current[i];
            if (fabsf(diff) <= maxStepDeg) current[i] = target[i];
            else current[i] += (diff > 0 ? maxStepDeg : -maxStepDeg);
        }
    }
};

inline ArmController armCtrl;
