# Hướng dẫn Chi tiết: Xây dựng Giả lập MuJoCo & Dáng đi IK cho Robot Dog 12-DOF

Tài liệu này giải thích từng bước cách tạo môi trường, dựng mô hình vật lý (`robot_dog.xml`), viết thuật toán Động học ngược (IK) và chạy giả lập trong `test_sim.py`.

---

## Phần 1: Chuẩn bị môi trường Python & MuJoCo trên Windows

### 1.1. Tại sao phải tạo môi trường ảo (`.venv`) riêng?
Mỗi dự án AI/Robotics cần phiên bản thư viện khác nhau (`mujoco`, `torch`, `numpy`). Nếu cài thẳng vào Python hệ thống dễ bị xung đột. Tạo thư mục `.venv` ngay trong `D:\fusion\.venv` giúp mọi thư viện gói gọn trong dự án.

### 1.2. Cài đặt Python & Tạo môi trường ảo `.venv`

**Bước A — Cài Python chuẩn trên Windows (nếu máy chưa có Python):**
1. Tải bản cài đặt từ [python.org/downloads](https://www.python.org/downloads/) (khuyên dùng **Python 3.11** hoặc **3.12**), hoặc mở PowerShell chạy:
   ```powershell
   winget install Python.Python.3.12
   ```
2. **Quan trọng:** Khi cài bằng file `.exe`, nhớ tích vào ô **"Add python.exe to PATH"** ở màn hình đầu tiên trước khi bấm *Install Now*.
3. Đóng và mở lại PowerShell, kiểm tra bằng lệnh `py --version` (thấy hiện `Python 3.12.x` là thành công).

**Bước B — Tạo `.venv` và cài thư viện:**
```powershell
# 1. Tạo môi trường ảo bằng Python vừa cài (đã có sẵn pip)
py -3 -m venv d:\fusion\.venv

# (Ghi chú: Nếu dùng Python tích hợp sẵn của Antigravity chưa có pip, tạo bằng đường dẫn:
#  & 'C:\Users\haith\AppData\Local\antigravity\python\2d8b5b2dd3d9552a\python.exe' -m venv d:\fusion\.venv
#  rồi tải get-pip.py để cài pip trước khi chạy bước 2)

# 2. Cài MuJoCo, thư viện tính toán, RL và gói DLL chạy C++ trên Windows
& 'd:\fusion\.venv\Scripts\python.exe' -m pip install "mujoco<4" numpy gymnasium stable-baselines3 msvc-runtime
```

### 1.3. Giải thích đoạn `os.add_dll_directory` ở đầu file Python
Trên một số máy Windows chưa cài sẵn bộ *Microsoft Visual C++ Redistributable*, khi `import mujoco` hoặc `import torch` sẽ báo lỗi `Could not find module 'mujoco.dll' (or one of its dependencies)`.
Đoạn code sau ở đầu file giúp Python tìm thấy file `msvcp140.dll` và `vcruntime140_1.dll` do gói `msvc-runtime` vừa cài vào `.venv`:

```python
import os, sys
if sys.platform == "win32":
    for _d in (sys.prefix, os.path.join(sys.prefix, "Scripts")):
        if os.path.isdir(_d):
            os.add_dll_directory(_d)
```

---

## Phần 2: Giải phẫu Mô hình Vật lý (`robot_dog.xml` - định dạng MJCF)

MuJoCo đọc mô hình robot từ file XML (gọi là **MJCF**). File `robot_dog.xml` có 5 khối chính:

### 2.1. Cấu hình vật lý (`<compiler>` và `<option>`)
```xml
<compiler angle="radian" autolimits="true"/>
<option timestep="0.002" integrator="implicitfast" gravity="0 0 -9.81" iterations="50" solver="Newton"/>
```
* `angle="radian"`: Toàn bộ góc quay tính bằng **radian** ($\pi \approx 3.1416 \text{ rad} = 180^\circ$).
* `timestep="0.002"`: Mỗi bước tính vật lý cách nhau **2 mili-giây** (500 lần/giây) để khớp nối và va chạm sàn chính xác.

### 2.2. Thông số mặc định & Giới hạn lực Servo (`<default>`)
```xml
<default class="mg996r">
  <position kp="22" kv="1.2" forcerange="-1.0 1.0"/>
</default>
<default class="servo25kg">
  <position kp="40" kv="2.0" forcerange="-2.4 2.4"/>
</default>
```
* Thay vì dùng động cơ "vô hạn lực" (dễ bị ảo khi đưa ra robot thật), ta giới hạn mô-men xoắn sát thực tế:
  * **MG996R** ở hông/vai: `forcerange="-1.0 1.0"` ($\approx 10\text{ kg}\cdot\text{cm}$).
  * **Servo 25kg** ở 4 khớp gối: `forcerange="-2.4 2.4"` ($\approx 24.5\text{ kg}\cdot\text{cm}$).
* `foot_rubber` đặt `friction="1.1 0.005 0.0001"` để mô phỏng đế cao su chống trượt ở đầu 4 bàn chân.

### 2.3. Cây phân cấp thân & 4 chân (`<worldbody>`)
Robot được dựng theo cấu trúc cha → con (Parent → Child):
1. **`trunk`** (Thân `0.300 × 0.115 × 0.075 m`, nặng `1.35 kg`): Có `<freejoint name="root"/>` cho phép thân tự do di chuyển và xoay 6 chiều trong không gian 3D.
2. **4 cụm chân** (`FL`, `FR`, `RL`, `RR`) gắn tại 4 góc `x = ±0.105 m`, `y = ±0.068 m`:
   * **`*_hip`** (Khớp 1): `<joint axis="1 0 0"/>` — xoay quanh trục **X** (dạng háng ra vào, *Hip Roll*).
   * **`*_thigh`** (Đùi `0.080 m`): `<joint axis="0 1 0"/>` — xoay quanh trục **Y** (đưa đùi tới lui, *Hip Pitch*).
   * **`*_calf`** (Cẳng `0.100 m`): `<joint axis="0 1 0"/>` — xoay quanh trục **Y** (gập duỗi gối, *Knee Pitch*), kết thúc bằng quả cầu bàn chân `*_foot`.

> **Quy tắc bàn tay phải quanh trục `+Y`:**
> Trục `+X` hướng về phía trước (mũi robot), trục `+Z` hướng lên trời, trục `+Y` hướng sang bên trái. Khi xoay một thanh đang chúc xuống (`-Z`) một góc **dương (`+θ`)** quanh `+Y`, đầu dưới sẽ quét về phía sau (**`-X`**). Nắm quy tắc này rất quan trọng để viết công thức IK đúng chiều!

### 2.4. Bộ truyền động (`<actuator>`), Cảm biến (`<sensor>`) và Tư thế đứng (`<keyframe>`)
* `<actuator>`: Khai báo 12 bộ điều khiển vị trí (`<position>`), nhận góc mục tiêu (radian) qua mảng `data.ctrl[0..11]`.
* `<sensor>`: Gắn IMU ảo (`framequat`, `gyro`, `accelerometer`) ở tâm thân và 4 cảm biến chạm (`touch`) ở 4 bàn chân.
* `<keyframe name="home">`: Lưu sẵn tư thế đứng gập gối (`hip_pitch = +0.55 rad`, `knee_pitch = -1.10 rad`) ở độ cao `z = 0.165 m` để reset mô phỏng ngay lập tức.

---

## Phần 3: Giải thích chi tiết code trong `test_sim.py`

### 3.1. Bộ giải Động học ngược 2 bậc tự do — `leg_ik(x, z)`
**Bài toán:** Ta muốn bàn chân đặt tại tọa độ `(x, z)` so với khớp hông (ví dụ đứng ở `x = 0`, `z = -0.145 m`), cần xoay `hip_pitch` và `knee_pitch` bao nhiêu radian?

```python
L1 = 0.080  # Đùi 8 cm
L2 = 0.100  # Cẳng 10 cm

def leg_ik(x: float, z: float) -> tuple[float, float]:
    d2 = np.clip(x * x + z * z, 0.04**2, (L1 + L2 - 0.005) ** 2)
    # 1. Định lý Cosin tìm góc gập gối (knee < 0)
    cos_k = np.clip((d2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2), -0.999, 0.999)
    knee = -np.arccos(cos_k)
    # 2. Tính góc hông (hip_pitch) bù cho độ gập của gối và hướng x
    alpha = np.arctan2(-x, -z)
    beta = np.arctan2(L2 * np.sin(-knee), L1 + L2 * np.cos(-knee))
    hip_pitch = alpha + beta
    return float(hip_pitch), float(knee)
```
* **Bước 1 (Giới hạn tầm với `d2`):** Khoảng cách từ hông tới bàn chân không thể dài hơn `L1 + L2` (`18 cm`), nên dùng `np.clip` để tránh lỗi toán học `arccos(> 1)`.
* **Bước 2 (Tính góc gối `knee`):** Áp dụng Định lý Cosin cho tam giác tạo bởi hông – gối – bàn chân:
  $$\cos(\theta_{\text{knee}}) = \frac{d^2 - L_1^2 - L_2^2}{2 L_1 L_2}$$
  Lấy dấu trừ (`-np.arccos`) để đầu gối gập đúng chiều tự nhiên.
* **Bước 3 (Tính góc hông `hip_pitch`):**
  * `alpha = atan2(-x, -z)` là góc từ phương thẳng đứng `-Z` đến đường thẳng nối hông–bàn chân (dùng `-x` vì theo quy tắc trục `+Y` ở mục 2.3, muốn đưa chân tới `+x` thì góc xoay quanh `+Y` phải âm).
  * `beta` là góc lệch của đùi so với đường nối hông–bàn chân. Cộng lại ta được góc chuẩn xác cho `hip_pitch`.

---

### 3.2. Tạo dáng đi chéo — `trot_ctrl(t)`
Dáng đi **Trot** (như chó chạy nước kiệu) chia 4 chân thành **2 cặp chéo** hoạt động ngược pha nhau:
* **Cặp 1:** Chân Trước Trái (`FL`, index `0`) + Chân Sau Phải (`RR`, index `3`) → `offset = 0.0`
* **Cặp 2:** Chân Trước Phải (`FR`, index `1`) + Chân Sau Trái (`RL`, index `2`) → `offset = 0.5` (lệch nửa chu kỳ)

Mỗi chu kỳ `p` chạy từ `0.0 → 1.0`:
1. **Pha nhấc chân (`p < 0.5`, Swing):**
   * Chân nhấc khỏi mặt đất theo hình cung sin: `fz = -0.145 + step_h * sin(pi * u)`.
   * Đồng thời đưa bàn chân từ sau ra trước (`fx` chạy từ `-speed_x` → `+speed_x`).
2. **Pha chống đất (`p >= 0.5`, Stance):**
   * Bàn chân giữ sát mặt đất (`fz = -0.145`).
   * Đẩy mặt đất từ trước ra sau (`fx` chạy từ `+speed_x` → `-speed_x`), giúp **thân robot tiến về phía trước (`+X`)**.

---

### 3.3. Vòng lặp mô phỏng MuJoCo (`run_viewer`)
```python
m = mujoco.MjModel.from_xml_path(xml_path)  # 1. Nạp bản thiết kế tĩnh
d = mujoco.MjData(m)                        # 2. Tạo bộ nhớ trạng thái động
mujoco.mj_resetDataKeyframe(m, d, 0)        # 3. Đặt robot vào tư thế "home"

with mujoco.viewer.launch_passive(m, d) as viewer:
    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    viewer.cam.trackbodyid = m.body("trunk").id  # Camera bám theo thân robot
    viewer.cam.distance = 0.65
    while viewer.is_running():
        d.ctrl[:] = trot_ctrl(d.time)       # 4. Gửi 12 góc mục tiêu vào servo
        mujoco.mj_step(m, d)                # 5. Cho vật lý chạy tiến 0.002s
        viewer.sync()                       # 6. Cập nhật hình ảnh lên màn hình
```

---

## Phần 4: Mở rộng sang Train AI / RL (`env.py` & `train_rl.py`)

Khi bạn đã hiểu `test_sim.py` (dùng công thức toán học IK cố định), thì **RL (`env.py` + `train_rl.py`)** hoạt động theo cơ chế:
1. **`env.py` (Môi trường):** Đóng gói `MjModel` & `MjData` thành chuẩn `gymnasium.Env`:
   * **Đầu vào (Observation — 47 con số):** Chiều cao thân `z`, góc nghiêng (`quat`), vận tốc dài/xoay, vị trí & vận tốc 12 khớp hiện tại, và hành động bước trước.
   * **Đầu ra (Action — 12 con số trong `[-1, 1]`):** Mức điều chỉnh góc cho 12 servo quanh tư thế `home`.
   * **Điểm thưởng (Reward):** Thưởng lớn nếu tiến theo trục `+X` (`2.0 * vx`), thưởng giữ thân thẳng đứng (`0.5 * upright`), phạt nếu lắc ngang hoặc giật cục.
2. **`train_rl.py`:** Dùng thuật toán **PPO** (`Stable-Baselines3`) cho robot thử hàng trăm nghìn bước trong MuJoCo để tự tìm ra cách bước đi tối ưu mà không cần viết công thức dáng đi bằng tay.
3. **Xuất model AI xuống ESP32-S3 (`export_ppo_to_cpp.py`):** Sau khi train xong file `robot_dog_ppo.zip`, chạy lệnh sau để tự động chuyển đổi thành file C++ `robot_dog_firmware/include/rl_policy.h` cho ESP32-S3:
   ```powershell
   & 'd:\fusion\.venv\Scripts\python.exe' d:\fusion\robot_dog_sim\export_ppo_to_cpp.py
   ```
