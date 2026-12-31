#pragma once
#include <math.h>
#include "config.h"

// Giai Dong hoc nguoc 2-DOF (don vi: mm va do)
// Input: (x_mm > 0 la tien, z_mm < 0 la huong xuong dat)
// Output: hip_deg, knee_deg (theo quy uoc hinh hoc trong ik_explained.html)
inline void leg_ik(float x_mm, float z_mm, float& hip_deg, float& knee_deg) {
    float d2 = x_mm * x_mm + z_mm * z_mm;
    float min_d = 45.0f;
    float max_d = L1_MM + L2_MM - 5.0f;
    if (d2 < min_d * min_d) d2 = min_d * min_d;
    if (d2 > max_d * max_d) d2 = max_d * max_d;

    // Dinh ly Cosin tim goc gap goi (am de goi gap ve phia truoc)
    float cos_k = (d2 - L1_MM * L1_MM - L2_MM * L2_MM) / (2.0f * L1_MM * L2_MM);
    if (cos_k < -0.999f) cos_k = -0.999f;
    if (cos_k >  0.999f) cos_k =  0.999f;
    float knee_rad = -acosf(cos_k);

    // Goc dui = alpha (nghieng duong d) + beta (bu goc gap goi)
    float alpha = atan2f(-x_mm, -z_mm);
    float beta  = atan2f(L2_MM * sinf(-knee_rad), L1_MM + L2_MM * cosf(-knee_rad));
    float hip_rad = alpha + beta;

    constexpr float RAD2DEG = 180.0f / PI;
    hip_deg  = hip_rad * RAD2DEG;
    knee_deg = knee_rad * RAD2DEG;
}

// Tinh 12 goc servo (deg hinh hoc) cho 4 chan theo dang di Trot tai thoi diem t_sec
// vx_mm: buoc tien/lui (mm, vd +30.. -30)
// yaw_rate: re trai/phai (-1.0 .. +1.0)
inline void compute_trot_pose(float t_sec, float vx_mm, float yaw_rate, float out_deg[12]) {
    constexpr float FREQ_HZ = 2.0f;
    constexpr float STEP_H_MM = 25.0f;
    // Do lech pha 4 chan: FL(0) & RR(3) = 0.0; FR(1) & RL(2) = 0.5
    const float offsets[4] = {0.0f, 0.5f, 0.5f, 0.0f};
    float phase_base = t_sec * FREQ_HZ;

    for (int leg = 0; leg < 4; ++leg) {
        bool is_left = (leg == 0 || leg == 2);
        // Neu re (yaw_rate != 0): ben trai va ben phai di toc do khac nhau
        float leg_stride = vx_mm + (is_left ? -yaw_rate * 22.0f : yaw_rate * 22.0f);

        float p = fmodf(phase_base + offsets[leg], 1.0f);
        float fx = 0.0f;
        float fz = STAND_Z_MM;

        if (fabsf(leg_stride) < 1.0f) {
            // Dang dung yen
            fx = 0.0f;
            fz = STAND_Z_MM;
        } else if (p < 0.5f) {
            // Pha nhac chan (Swing): u chay 0 -> 1
            float u = p / 0.5f;
            fx = leg_stride * (2.0f * u - 1.0f);
            fz = STAND_Z_MM + STEP_H_MM * sinf(PI * u);
        } else {
            // Pha chong dat (Stance): day mat dat tu truoc ve sau
            float u = (p - 0.5f) / 0.5f;
            fx = leg_stride * (1.0f - 2.0f * u);
            fz = STAND_Z_MM;
        }

        float hp = 0.0f, kn = 0.0f;
        leg_ik(fx, fz, hp, kn);

        out_deg[leg * 3 + 0] = 0.0f; // Hip Roll tam giu thang 0 deg
        out_deg[leg * 3 + 1] = hp;
        out_deg[leg * 3 + 2] = kn;
    }
}
