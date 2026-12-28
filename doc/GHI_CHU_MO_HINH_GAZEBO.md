# Ghi chú kỹ thuật: mô hình multirotor trong Gazebo cho ArduPilot SITL

Các quy ước bắt buộc khi dựng mô hình Gazebo chạy với ArduCopter SITL qua `ArduPilotPlugin`,
áp dụng cho mô hình robot bay–chạy: `src/atmo_robot/models/atmo_base/`, `atmo/`, `atmo_with_ardupilot/`,
`config/gazebo-atmo.parm` (tất cả sinh từ `src/atmo_robot/tools/gen_atmo_model.py`).

Phải giữ đúng các mục dưới đây, nếu không mô hình sẽ lật ngay khi cất cánh, không spawn
được, hoặc RViz không hiện hình.

---

## 1. Hệ trục cảm biến IMU

ArduPilot dùng hệ thân **x trước, y phải, z xuống**. Cảm biến Gazebo mặc định ra theo
hệ z lên, và `ArduPilotPlugin` gửi nguyên dữ liệu IMU sang SITL, không đổi hệ.
Vì vậy cảm biến IMU phải xoay 180° quanh x:

```xml
<sensor name="imu_sensor" type="imu">
  <pose degrees="true">0 0 0 180 0 0</pose>
  ...
</sensor>
```

| | Có xoay 180° | Không xoay |
|---|---|---|
| Gia tốc z khi đứng yên | −9,81 (đúng) | +9,81 |
| ArduPilot hiểu là | đứng thẳng | **lộn ngược**, lật ngay khi cất cánh |

Kèm theo, trong `ArduPilotPlugin`:

```xml
<modelXYZToAirplaneXForwardZDown degrees="true">0 0 0 180 0 0</modelXYZToAirplaneXForwardZDown>
<gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>
<imuName>base_link::imu_sensor</imuName>
```

## 2. Mô hình lực đẩy và vòng tốc độ motor

Dùng `LiftDrag` (2 lá mỗi cánh) + vòng tốc độ của `ArduPilotPlugin`, giống iris. Không dùng
`MulticopterMotorModel` của PX4, và không dùng thêm `ApplyJointForce`, vì nó tranh quyền
điều khiển khớp với `ArduPilotPlugin` trong DART.

- Thứ tự kênh theo Quad-X: SERVO1 trước-phải CCW, SERVO2 sau-trái CCW, SERVO3 trước-trái CW,
  SERVO4 sau-phải CW. Cánh CCW có `multiplier` dương, cánh CW có `multiplier` âm (trục khớp +z).
- `LiftDrag`: cánh CCW thì lá `cp = +x` có `forward = +y`; cánh CW thì `forward = −y`.
  Lá đối diện (`cp = −x`) đổi dấu `forward`.
- Lực đẩy tối đa một cánh, với ω_max = `multiplier` và r = |cp|:
  T = ρ·(ω_max·r)²·A·cla·a0 (2 lá). Tỉ số mô-men cản / lực đẩy = (cda/cla)·r.
  atmo dùng hai công thức này để đặt `area` và `cda` (xem `tools/gen_atmo_model.py`).

### Giới hạn `p_gain` của vòng tốc độ

Với P thuần, bước 1 ms, vòng tốc độ ổn định khi `p_gain < 2·Izz_cánh / dt`.

| Mô hình | Izz cánh (kg·m²) | Giới hạn | `p_gain` dùng |
|---|---|---|---|
| iris (mẫu của ardupilot_gazebo, để tham chiếu) | 1,7·10⁻⁴ | 0,33 | 0,20 |
| atmo | 1,5·10⁻⁵ | 0,030 | 0,008 |

`damping` của khớp cánh để nhỏ (0,0001). Damping lớn với P thuần làm motor không đạt
tốc độ đặt, nên thiếu lực nâng.

## 3. PID tư thế của ArduPilot

Chỉ dùng khi bay bằng bộ điều khiển có sẵn của ArduPilot (không dùng `atmo_control`).
Hệ số PID tốc độ góc được quy đổi từ một quadrotor đã chỉnh tốt theo **độ nhạy**
= (lực đẩy × cánh tay đòn) / quán tính: robot nhạy bằng k lần mẫu thì chia hệ số cho k.
Mẫu tham chiếu là quadrotor 2 kg cánh tay 0,174 m (Ixx 0,0217, Izz 0,040 kg·m²,
P roll/pitch 0,065, P yaw 0,046):

| Kênh | Độ nhạy atmo so với mẫu | Hệ số P dùng |
|---|---|---|
| Roll | 0,345× | 0,19 |
| Pitch | 0,426× | 0,15 |
| Yaw | 2,05× | 0,022 |

Tham số chung cho SITL: `ARMING_CHECK 0`, `COMPASS_USE 1` (chỉ một la bàn trong mô hình),
`MOT_THST_HOVER` ước lượng từ mg / lực đẩy tối đa, kèm `MOT_HOVER_LEARN 2`.

## 4. Cấu trúc file mô hình

```
<tên>_base (hoặc atmo)/model.sdf   khâu, khớp, cảm biến (cơ khí thuần)
        ↑ <include merge="true">
<tên>_with_ardupilot/model.sdf     + LiftDrag, ArduPilotPlugin, JointStatePublisher, Odometry
```

Launch (`ardupilot_gz_bringup/launch/robots/*.launch.py`, `atmo_robot/launch/robots/atmo.launch.py`)
đọc file `_with_ardupilot`, thay tên robot và cổng SITL, rồi gọi `robot.launch.py` chung.

## 5. Tương thích với `robot_state_publisher` / RViz

`robot_state_publisher` chuyển SDF sang URDF bằng `sdformat_urdf`:

- **Không dùng hình `<plane>`** trong visual/collision: `sdformat_urdf` không hỗ trợ, nên
  `robot_description` không được phát và `ros_gz_sim create` chờ mãi.
  Thay bằng `<box>` mỏng (dày 1 mm).
- **Mesh dùng `package://<gói>/models/...`**, không dùng `model://`. RViz tải mesh qua
  `resource_retriever` và chỉ hiểu `package://`. `<include>` thì vẫn dùng `model://`.
- Gói chứa mô hình phải thêm `share/` và `share/<gói>/models` vào `GZ_SIM_RESOURCE_PATH`
  (environment hook, xem `src/atmo_robot/hooks/`).

## 6. Va chạm bánh xe (atmo)

Vành bánh nghiêng chạm đất bằng mép. Va chạm hình trụ cho pháp tuyến sai ở mép, làm cơ cấu
gập tự hãm và bánh không rẽ trượt được. atmo dùng một vòng 36 quả cầu bán kính bằng nửa
bề rộng vành (biên dạng lốp tròn). Chi tiết và kết quả đo: [atmo_robot.md](atmo_robot.md).

## 7. Khác biệt mô phỏng và thực tế

| | Mô phỏng | Phần cứng thật |
|---|---|---|
| Lực đẩy | LiftDrag hiệu chỉnh theo k̄_T, k̄_M | khí động học thật, cần đo trên bàn thử |
| Tốc độ motor | vòng P trong plugin | ESC vòng kín |
| Hệ trục IMU | phải xoay 180° trong SDF | mạch bay đã đúng quy ước, chỉ cần `AHRS_ORIENTATION` khi lắp lệch |
