# Khóa học Chuyên sâu: Phân tích Mạch điện Thông dụng Thực tế

Khóa học này đi sâu vào **cách đọc hiểu, phân tích dòng chảy và thiết kế/sửa chữa** các mạch điện tử & điện dân dụng phổ biến nhất ngoài đời thực.

## Danh sách 8 Chuyên đề

1. **Chuyên đề 1 — Mạch Hạ Áp (Buck Converter: `LM2596` / `XL4015`)**
   - Giải phẫu từng linh kiện trên bo mạch thật: Tụ vào/ra, Cuộn cảm `L`, Diode Schottky, và **cầu phân áp hồi tiếp `FB`** (tại sao vặn biến trở lại chỉnh được áp ra!).
2. **Chuyên đề 2 — Mạch Tăng Áp (Boost Converter: `MT3608` / `XL6009`)**
   - Bí quyết biến `3.7V` thành `12V` bằng cách nạp cuộn cảm xuống `GND` rồi cộng nối tiếp với nguồn.
3. **Chuyên đề 3 — Mạch Ổn Áp & Nguồn Chỉnh dòng (`7805`, `LM317`, `TL431`)**
   - Cách IC giữ chuẩn `1.25V` trên chân `ADJ`, công thức tính trở chỉnh áp và tụ chống tự kích.
4. **Chuyên đề 4 — Mạch Cầu H (`H-Bridge`: 4 MOSFET / `L298N`)**
   - Điều khiển động cơ quay Thuận / Ngược / Phanh và phòng tránh lỗi chập nguồn (*Shoot-through*).
5. **Chuyên đề 5 — Mạch Điện Dân dụng & Cách ly quang (`Mạch Cầu thang`, `Relay`, `Opto PC817`)**
   - Sơ đồ **mạch đèn cầu thang** (2 công tắc 3 cực), mạch giữ trạng thái (*Self-holding Relay*), và dùng ESP32 `3.3V` bật/tắt thiết bị `220V AC` an toàn qua Opto.
6. **Chuyên đề 6 — Mạch Tự động Chuyển nguồn (UPS Mini & Sạc `TP4056`)**
   - Tự chuyển giữa nguồn Adapter và Pin dự phòng không bị reset ESP32.
7. **Chuyên đề 7 — Mạch So sánh & Khuếch đại (`Op-Amp LM358`)**
   - Mạch cảm biến ánh sáng tự bật đèn (Quang trở + `LM358`), mạch phát hiện quá dòng.
8. **Chuyên đề 8 — Mạch Tạo xung & Định thời (`NE555`)**
   - Mạch nháy đèn, mạch hẹn giờ tắt đèn cầu thang, tạo PWM không cần lập trình.
