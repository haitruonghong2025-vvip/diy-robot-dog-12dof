# Trạng thái Dự án — DIY Robot Dog 12-DOF + Tay gắp 6-DOF

> **Hướng dẫn cho AI khi mở trên máy mới:**
> Hãy đọc file này cùng với `robot_dog_electronics/WIRING_AND_PINOUT.md` và `robot_dog_sim/test_sim.py` để nắm đầy đủ ngữ cảnh trước khi tiếp tục **Giai đoạn 4** hoặc **Giai đoạn 5**.

---

## 1. Thông số Phần cứng đã chốt

* **Cơ khí (DIY cắt nhựa PVC bằng tay, KHÔNG in 3D):**
  * Thân hộp: `300 × 115 × 75 mm` bằng **PVC `2 mm`** (+ tấm đệm gia cố lưng `3 mm` `90 × 90 mm` tại `X = +20 mm` để gắn tay gắp).
  * Chân: Đùi (`Femur`) = **`80 mm`**, Cẳng (`Tibia`) = **`100 mm`** bằng **PVC `3 mm`**.
* **Động cơ (Tổng 18 servo):**
  * **12 servo chân:** 8× **MG996R** (Hip Roll & Hip Pitch) + 4× **Servo 25kg** (4 khớp gối `Knee`).
  * **6 servo tay gắp 6-DOF gắn lưng:** 3× **MG996R** (Base/Shoulder/Elbow) + 3× **MG90S** (Wrist Pitch/Roll/Gripper).
* **Điện tử & Nguồn:**
  * Vi điều khiển: **ESP32-S3 N16R8** (tránh `GPIO 26–37` dùng cho Flash/Octal PSRAM).
  * Điều khiển servo: **2× PCA9685** chung bus I2C (`GPIO 8 = SDA`, `GPIO 9 = SCL`):
    * Mạch #1 (`0x40` mặc định): 12 servo chân (`CH0–CH11`).
    * Mạch #2 (`0x41` đã hàn cầu `A0`): 6 servo tay gắp (`CH0–CH5`).
  * Nguồn: **Pin 3S Li-ion (12.6V)** + BMS 3S ≥ 25A → **Buck 300W 20A chỉnh `6.0V`** (cấp `V+` servo, có tụ `2200µF`) + **LM2596 3A chỉnh `5.0V`** (cấp ESP32-S3 & LD2410B). Logic `VCC` của PCA9685 & VL53L1X lấy `3.3V` từ ESP32-S3.
  * Cảm biến: **2× VL53L1X** (Laser ToF né vật cản, I2C, `XSHUT` trên `GPIO 10/11`), **1× LD2410B** (Radar phát hiện người để quay mặt tương tác, UART1 `GPIO 17/18`), **Camera** trên ESP32-S3.

---

## 2. Tiến độ các Giai đoạn

- [x] **Giai đoạn 1 — Thiết kế CAD khung PVC (Autodesk Fusion):**
  * Đã dựng & lưu trong `robot_dog_cad/` (`DIY_Robot_Dog_12DOF.f3d`, `.step`, `.stl`, ảnh render, và **10 file 2D `.dxf` tỉ lệ 1:1** trong `robot_dog_cad/dxf/`).
- [x] **Giai đoạn 2 — Thiết kế mạch điện & đấu dây:**
  * Tài liệu chi tiết: `robot_dog_electronics/WIRING_AND_PINOUT.md`
  * Sơ đồ hình tương tác: `robot_dog_electronics/wiring_diagram.html`
- [x] **Giai đoạn 3 — Mô phỏng vật lý MuJoCo & Train RL:**
  * `robot_dog_sim/robot_dog.xml`: Mô hình MJCF dùng đơn vị `degree`, giới hạn lực thật MG996R (`1.0 N·m`) & 25kg (`2.4 N·m`).
  * `robot_dog_sim/test_sim.py`: Giải IK 2-DOF + dáng đi Trot tiến thẳng (`+0.355 m` / 3s) + viewer bám thân.
  * `robot_dog_sim/env.py` & `train_rl.py`: Đã nâng cấp lên **Residual RL** (IK Trot nền + AI bù góc PPO), đạt **`+1.040 m` / 3s** (`robot_dog_ppo.zip`).
  * Tài liệu học chi tiết: `robot_dog_sim/HUONG_DAN_MUJOCO_CHI_TIET.md` và `robot_dog_sim/ik_explained.html`.

---

## 3. Việc cần làm tiếp theo

- [x] **Giai đoạn 4 — Firmware ESP32-S3 N16R8 (PlatformIO / Arduino):**
  * Đã tạo tại `robot_dog_firmware/`: `platformio.ini`, `include/config.h`, `src/kinematics.h`, `src/main.cpp`, và `include/rl_policy.h` (xuất từ `robot_dog_sim/export_ppo_to_cpp.py`).
- [x] **Giai đoạn 5 — Tích hợp Cảm biến & Gắp đồ 6-DOF (Bản nền):**
  * `robot_dog_firmware/include/sensors.h`: Đọc 2× VL53L1X (`0x30` & `0x29` qua `XSHUT`) để né vật cản + Radar LD2410B (`UART1`) phát hiện người (dừng khi `< 60 cm`).
  * `robot_dog_firmware/include/arm_6dof.h`: Điều khiển mượt & chuỗi gắp đồ theo góc cố định (`ARM_POSE_REACH → GRAB → LIFT → HOME`), điều khiển qua Web UI `192.168.4.1`.

---

## 4. Phần mở rộng chờ làm tiếp (khi có đủ phần cứng)

- [ ] **Camera + Tự xoay hướng về phía người & Gắp đồ chính xác:**
  * **Hiện trạng chưa bật Camera** vì chưa chốt mã board ESP32-S3 Camera (Freenove / ESP32-S3-CAM / ESP32-S3-EYE có chân DVP khác nhau).
  * **Hướng về phía người:** LD2410B chỉ đo khoảng cách 1D (không biết trái/phải). Khi tích hợp Camera, dùng tâm người trên khung hình để điều khiển `cmdYaw` quay thân robot đối diện người.
  * **Gắp đồ chính xác:** Dùng Camera căn giữa vật + dùng 2× VL53L1X căn khoảng cách tới tầm với tay + viết hàm **IK cho cánh tay 6-DOF** thay cho bộ góc cố định hiện tại.
- [ ] **Hiệu chuẩn thực tế:** Chỉnh `legOffsetDeg[12]` trong `config.h` sau khi lắp horn servo lên khung PVC thật; nếu muốn chạy AI (`rl_policy.h`) trên robot thật cần gắn thêm **IMU (MPU6050)** lên bus I2C `GPIO 8/9`.

---

## 5. Tổng kết theo Bộ Plugin Antigravity (Mục 1–6)

| Mục | Plugin | Trạng thái | Ghi chú |
| :--- | :--- | :--- | :--- |
| **1** | **Robotics Overview** | *Không cần cài* | Tài liệu điều hướng chung. |
| **2** | **CAD and Simulation** | **Đã xong 100%** | Khung PVC trong Fusion 360 (`robot_dog_cad/`) + Sơ đồ mạch (`robot_dog_electronics/`). |
| **3** | **Robotics Hardware Design** | *Bỏ qua* | Chuyên in 3D; dự án dùng PVC cắt tay không in 3D. |
| **4** | **Robotics Simulation (MuJoCo)** | **Đã xong 100%** | `robot_dog_sim/` (MJCF độ, IK Trot, Residual RL, `export_ppo_to_cpp.py`, tài liệu học). |
| **5** | **Robotics Planning & Control** | **Xong bản nền** | `robot_dog_firmware/` (IK, Trot, Web, VL53L1X, LD2410B, tay 6-DOF). **Chờ:** Camera + IK tay gắp. |
| **6** | **Human-Robot Interaction (HRI)** | **Chưa làm** | Cử chỉ biểu cảm xã hội (vẫy tay chào, gật đầu, tương tác người). |
