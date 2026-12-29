# DIY Robot Dog 12-DOF + Tay gắp 6-DOF (Khung PVC)

Dự án chế tạo Robot Dog 12-DOF dùng khung nhựa PVC cắt tay (2mm cho thân, 3mm cho khớp chân), điều khiển bằng ESP32-S3 N16R8 và 2 mạch PCA9685.

## Cấu trúc thư mục
- `robot_dog_cad/`: File thiết kế Autodesk Fusion (`.f3d`), `.step`, `.stl`, ảnh render và 10 file `2D .dxf` (tỉ lệ 1:1) để cắt PVC.
- `robot_dog_electronics/`: Sơ đồ đấu dây (`WIRING_AND_PINOUT.md`, `wiring_diagram.html`).

## Thông số chính
- **Thân:** `300 × 115 × 75 mm` (PVC 2mm + tấm gia cố lưng 3mm)
- **Chân:** Femur `80 mm`, Tibia `100 mm` (PVC 3mm)
- **Servo:** 8× MG996R (hông/vai) + 4× 25kg (4 khớp gối) + tay gắp 6-DOF (3× MG996R + 3× MG90S)
- **Mạch & Cảm biến:** ESP32-S3 N16R8, 2× PCA9685 (`0x40`, `0x41`), 2× VL53L1X, Radar LD2410B, Camera, Buck 300W 20A (`6.0V`), LM2596 (`5.0V`), Pin 3S Li-ion.
