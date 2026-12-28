# atmo_robot: robot bay–chạy biến hình (giải pháp B, bản 2 kg)

Mô hình mô phỏng và mô tả robot theo tài liệu thiết kế trong
[`doc/thiet_ke/`](thiet_ke/): bản vẽ (`Ban ve/`), trang 3D
(`Robot bay–chạy_ mô hình 3D.html`) và báo cáo `Mo_hinh_hoa_robot_bay_chay.docx`.

Mã nguồn ở `src/atmo_robot/`; đường dẫn file trong bảng tính từ thư mục đó.

| File | Dùng cho |
|---|---|
| `models/atmo_base/model.sdf` | Gazebo: thân, 2 tay gập, 4 vành bánh, 4 cánh, cảm biến (IMU/GPS/baro/mag) |
| `models/atmo/model.sdf` | `<include>` atmo_base + servo gập, motor bánh |
| `models/atmo_with_ardupilot/model.sdf` | `<include>` atmo + lực đẩy cánh (LiftDrag) + ArduPilotPlugin cho SITL |
| `urdf/atmo.urdf` | ROS (robot_state_publisher, RViz, MoveIt), MATLAB `importrobot`, PyBullet… — không dùng cho Gazebo/SITL |
| `models/atmo/meshes/*.stl` | Vành bánh, vành răng 126T, đai Ω (hiển thị) |
| `config/gazebo-atmo.parm` | Tham số ArduCopter (Quad-X, PID quy đổi theo độ nhạy, tham số cho đường passthrough của `atmo_control`) |
| `tools/gen_atmo_model.py` | **Nguồn duy nhất của thông số**: sinh lại SDF, URDF, STL |

Sửa thông số (a, b, c, khối lượng, quán tính, lực đẩy…) trong `P` của
`tools/gen_atmo_model.py`, chạy `python3 src/atmo_robot/tools/gen_atmo_model.py`
rồi `colcon build --packages-select atmo_robot`. Không sửa tay các file sinh ra.

## Quy ước

- Hệ trục x trước, y trái, z lên; `base_link` ở tâm thân, ngang trục khớp (giống tài liệu).
- `fold_left_joint`, `fold_right_joint` = φ: 0 bay, π/2 chạy (giới hạn −0,02 … π/2 + 0,02).
- Cụm i: 1 trước-phải CCW, 2 sau-trái CCW, 3 trước-trái CW, 4 sau-phải CW
  (trùng motor 1–4 của ArduPilot Quad-X, SERVO1–4).
- `wheel_i_joint` > 0 là chạy tới khi φ = π/2. Bánh 2, 3 (trái) chung một motor
  qua đai, bánh 1, 4 (phải) chung một motor; trong URDF bánh 3 mimic 2, bánh 4 mimic 1.

## Chạy

```bash
colcon build --packages-select atmo_robot
source install/setup.bash

# Gazebo + ArduCopter SITL + MAVROS, spawn dạng xe (cánh gập hẳn, φ0 = π/2)
ros2 launch atmo_robot atmo_runway.launch.py
# đặt ở cấu hình bay (cánh mở)
ros2 launch atmo_robot atmo_runway.launch.py phi0:=0.0 z:=0.05
# chỉ xem URDF trong RViz (không cần Gazebo), φ tự quét 0 ↔ 90°
ros2 launch atmo_robot display.launch.py
```

Đối số launch hay dùng: `phi0` (góc gập ban đầu, rad; mặc định 1.5708 = dạng xe gập hẳn),
`z` (độ cao spawn; mặc định 0.18 cho dạng xe, 0.05 khi bay),
`use_gz_sim_gui:=false` (không giao diện), `use_mavros`, `ground_fold_assist`,
`track_scale` (χ, hệ số giãn vết bánh bù trượt khi rẽ; Gazebo đo được 3,2, mặc định 1).

Topic (namespace `/atmo`):

| Topic | Kiểu | Ý nghĩa |
|---|---|---|
| `phi_ref` | `std_msgs/Float64` | góc gập mong muốn (rad), đi theo đa thức bậc 5, φ̇ ≤ π/4 rad/s |
| `cmd_vel` | `geometry_msgs/Twist` | chạy đất: `linear.x` m/s, `angular.z` rad/s (chỉ khi φ ≥ 57°); ω_L,R = (v ∓ ω·χ·l_b)/R_w |
| `ground_contact` | `std_msgs/Bool` | (tùy chọn) bộ điều khiển báo đang chạm đất; dùng thay trạng thái FCU khi quyết định lắc bánh lúc gập |
| `phi` | `std_msgs/Float64` | φ đo được |
| `fold_left_cmd`, `fold_right_cmd` | `std_msgs/Float64` | lệnh servo trực tiếp (rad) |
| `wheel_left_cmd`, `wheel_right_cmd` | `std_msgs/Float64` | lệnh tốc độ bánh trực tiếp (rad/s) |
| `joint_states`, `odometry`, `imu` | | từ Gazebo |

Bay bằng bộ điều khiển có sẵn của ArduPilot (MAVROS ở `/mavros`, MAVLink UDP 14550). Bộ điều khiển của đề tài (7 luật, nhiệm vụ chạy – bay – chạy tự động) nằm ở gói `atmo_control`: xem [atmo_control.md](atmo_control.md).

```bash
ros2 topic pub --once /atmo/phi_ref std_msgs/msg/Float64 "{data: 1.5708}"
ros2 topic pub -r 10 /atmo/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
```

## Gập khi đứng trên bánh

Đổi φ khi đứng trên đất buộc điểm chạm trượt ngang. Với μ = 0,8 và bánh đứng yên,
ma sát tĩnh hãm cơ cấu ở khoảng 45–60°. Kết quả thử trên Gazebo + SITL (gập từ
trạng thái đứng yên):

| Cách hỗ trợ | Kết quả |
|---|---|
| Không hỗ trợ | kẹt ở ~45° |
| Servo tăng lên 20 N·m | vẫn kẹt ở ~45° |
| Lực đẩy đỡ 60–100 % trọng lượng (`thrust`) | kẹt ở ~61° |
| Lăn bánh tới–lui ±2 rad/s (`roll`) | 0→70→90→50→90° đều tới đích, xê dịch < 3 cm |

Tham số `ground_fold_assist` của `atmo_morph_drive` (đối số launch cùng tên):

- `roll` (mặc định): lăn bánh tới–lui trong lúc gập;
- `thrust`: GUIDED + arm, giữ thân ngang và đỡ 60 % trọng lượng bằng lực đẩy
  (`GUID_OPTIONS = 8`), gập xong thì tắt lực đẩy và disarm;
- `both`, `none`.

Nên kiểm chứng hiện tượng này trên mẫu thật (lốp TPU, mặt nền thật).

## URDF và triển khai trên robot thật

`urdf/atmo.urdf` có 15 khâu (thân, 2 tay, 4 bánh, 4 cánh, `base_inertia` mang quán tính thân, `imu_link`, `gps_link`,
`fcu_link`) và khớp, khối lượng, quán tính, va chạm giống hệt SDF. Đã kiểm tra:
`check_urdf` hợp lệ, tổng khối lượng 2,022 kg, động học thuận khớp công thức tài liệu
(l_b, z_g ở φ = 0°, 45°, 70°, 90°).

- **ROS 2 / RViz / MoveIt:** `ros2 launch atmo_robot display.launch.py demo:=false`
  rồi để driver phát `/joint_states`.
- **Driver phần cứng** cần phát: `fold_left_joint`, `fold_right_joint` (encoder trục
  khớp, rad), `wheel_2_joint` (trái), `wheel_1_joint` (phải) = góc encoder motor bánh
  ÷ 6,3. Bánh 3, 4 là mimic; cánh không cần phát.
- **MATLAB:** `robot = importrobot("atmo.urdf", "MeshPath", "<đường dẫn>/models/atmo/meshes")`.
- **Ngoài ROS (PyBullet, Isaac…):** đổi `package://atmo_robot/models/atmo/meshes/` thành
  đường dẫn tương đối tới thư mục `meshes`.

## Giới hạn của mô hình

- ArduPilot được chỉnh cho φ = 0. Bay ở φ ≠ 0 (cất cánh, đáp 45°) vẫn chạy nhưng
  chưa có bù hình học (cos φ, cánh tay đòn thay đổi) như bộ điều khiển MPC trong tài liệu.
- Lực đẩy dùng LiftDrag với ω tối đa 838 rad/s (như mẫu iris của ardupilot_gazebo), hiệu chỉnh để có
  k̄_T = 13 N và k̄_M = 0,013 m; chưa có hiệu ứng mặt đất và phần đĩa cánh bị che.
- Hai bánh cùng bên được điều khiển bằng hai bộ điều tốc cùng lệnh, không ràng buộc
  cứng như đai thật.
- Khối lượng, quán tính là ước tính; cân và đo trên mẫu thật rồi cập nhật `P`.
