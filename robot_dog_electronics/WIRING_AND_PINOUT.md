# Sơ đồ Mạch điện & Đấu dây — DIY Robot Dog 12-DOF + Tay gắp 6-DOF

## 1. Hệ thống Nguồn (Power Distribution)

```
[Pin 3S Li-ion 11.1V–12.6V]
   │
   ▼
[BMS 3S >= 25A] ──► [Công tắc tổng 30A + Cầu chì 20A]
   │
   ├──► [Buck 300W 20A] ──(Chỉnh 6.0V)──┬──► PCA9685 #1 (0x40) V+  (+ Tụ 2200µF/16V)
   │                                    └──► PCA9685 #2 (0x41) V+  (+ Tụ 2200µF/16V)
   │
   └──► [LM2596 3A] ──────(Chỉnh 5.0V)──┬──► ESP32-S3 N16R8 (chân 5V / VIN)
                                        └──► Radar LD2410B (VCC 5V)
```

> **Lưu ý an toàn bắt buộc:**
> 1. **Chỉnh áp trước khi cắm tải:** Vặn biến trở Buck 300W xuống **`6.0V`** (an toàn cho MG996R, đủ khỏe cho servo 25kg) và LM2596 xuống **`5.0V`** bằng đồng hồ đo trước khi nối vào mạch.
> 2. **VCC logic của PCA9685 & VL53L1X lấy từ chân `3V3` của ESP32-S3** (tuyệt đối không cấp `5V` vào chân VCC của PCA9685 khi nối I2C trực tiếp với ESP32-S3).
> 3. **Nối chung GND (Mass)** toàn bộ hệ thống tại 1 điểm (Star Grounding).
> 4. **Dây nguồn servo:** Dùng dây `16–18 AWG` từ Buck 20A đến thanh `V+` của 2 mạch PCA9685 và gắn tụ hóa `1000µF–2200µF / 16V` ở mỗi mạch để tránh sụt áp reset ESP32.

---

## 2. Bảng Chân GPIO — ESP32-S3 N16R8

*(Tránh các chân `GPIO 26–37` vì bản N16R8 dùng cho Flash & Octal PSRAM)*

| Thiết bị | Chân Thiết bị | Chân ESP32-S3 | Ghi chú |
| :--- | :--- | :--- | :--- |
| **Bus I2C chung** *(PCA9685 #1, #2 + 2× VL53L1X)* | `SDA` | `GPIO 8` | Giao tiếp I2C 400kHz |
| | `SCL` | `GPIO 9` | Giao tiếp I2C 400kHz |
| **VL53L1X (Trái)** | `XSHUT` | `GPIO 10` | Đổi địa chỉ sang `0x30` |
| **VL53L1X (Phải)** | `XSHUT` | `GPIO 11` | Giữ địa chỉ mặc định `0x29` |
| **Radar LD2410B** | `RX` | `GPIO 17` (UART1 TX) | Tốc độ baud 256000 |
| | `TX` | `GPIO 18` (UART1 RX) | Nhận khoảng cách & trạng thái người |
| | `OUT` | `GPIO 12` | Tín hiệu Digital có người (tùy chọn) |
| **Pin Monitor** | Cầu phân áp 3S (`100kΩ / 27kΩ`) | `GPIO 1` (ADC1) | Đọc điện áp pin (12.6V → ~2.68V) |

---

## 3. Phân bổ 18 Kênh Servo trên 2 mạch PCA9685

### Mạch 1 — PCA9685 (`0x40` mặc định): 12 Servo Chân Robot Dog
| Kênh | Vị trí khớp | Loại Servo |
| :--- | :--- | :--- |
| `CH0` | Chân Trước Trái (`FL`) — Hip Roll (Xoay hông) | MG996R |
| `CH1` | Chân Trước Trái (`FL`) — Hip Pitch (Đùi) | MG996R |
| `CH2` | Chân Trước Trái (`FL`) — Knee Pitch (Gối) | **Servo 25kg** |
| `CH3` | Chân Trước Phải (`FR`) — Hip Roll | MG996R |
| `CH4` | Chân Trước Phải (`FR`) — Hip Pitch | MG996R |
| `CH5` | Chân Trước Phải (`FR`) — Knee Pitch | **Servo 25kg** |
| `CH6` | Chân Sau Trái (`RL`) — Hip Roll | MG996R |
| `CH7` | Chân Sau Trái (`RL`) — Hip Pitch | MG996R |
| `CH8` | Chân Sau Trái (`RL`) — Knee Pitch | **Servo 25kg** |
| `CH9` | Chân Sau Phải (`RR`) — Hip Roll | MG996R |
| `CH10` | Chân Sau Phải (`RR`) — Hip Pitch | MG996R |
| `CH11` | Chân Sau Phải (`RR`) — Knee Pitch | **Servo 25kg** |
| `CH12–15` | *Dự phòng* | — |

### Mạch 2 — PCA9685 (`0x41` hàn cầu A0): Cánh tay 6-DOF
| Kênh | Vị trí khớp | Loại Servo |
| :--- | :--- | :--- |
| `CH0` | Base Yaw (Xoay đế tay) | MG996R |
| `CH1` | Shoulder Pitch (Vai tay) | MG996R |
| `CH2` | Elbow Pitch (Khuỷu tay) | MG996R |
| `CH3` | Wrist Pitch (Gập cổ tay) | MG90S |
| `CH4` | Wrist Roll (Xoay cổ tay) | MG90S |
| `CH5` | Gripper (Đóng/mở kẹp) | MG90S |
| `CH6–15` | *Dự phòng (ví dụ: Pan/Tilt Camera)* | — |
