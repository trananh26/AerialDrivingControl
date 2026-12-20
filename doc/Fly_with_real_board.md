# Chạy robot bay–chạy trên phần cứng thật: Raspberry Pi + Pixhawk (ArduCopter)

Bộ điều khiển của đề tài (`atmo_control`) chạy trên Raspberry Pi. Pixhawk giữ vai trò
cảm biến + EKF + an toàn, và ghi PWM mà ROS tính ra xuống 4 ESC qua script Lua.
Servo gập và motor bánh do driver phần cứng trên Pi điều khiển.

```
Laptop (Ubuntu) ──WiFi/SSH──> Raspberry Pi (ROS 2 + MAVROS + atmo_robot + atmo_control
                                   │ USB                 + driver servo gập / motor bánh)
                                   ▼
                               Pixhawk (ArduCopter + atmo_passthrough.lua) ──> 4 ESC
```

## 0. Nối phần cứng

- Cổng USB của Pi cắm vào cổng USB của Pixhawk. Trên Pi, Pixhawk hiện ra là
  `/dev/ttyACM0` (kiểm tra bằng `ls /dev/ttyACM*`). Không dùng radio telemetry 57600:
  không đủ băng thông cho 100 Hz RC override + 100 Hz tư thế.
- 4 ESC nối SERVO1–4 theo thứ tự Quad-X: 1 trước-phải CCW, 2 sau-trái CCW,
  3 trước-trái CW, 4 sau-phải CW.
- Servo gập và motor bánh nối vào Pi (hoặc mạch điều khiển riêng) qua driver của bạn.

## 1. Vào Raspberry Pi qua SSH

1. Cho Pi và laptop vào **cùng một mạng WiFi** (ví dụ hotspot điện thoại mà Pi đã lưu).
2. Trên laptop, xem dải mạng: `ip -4 addr | grep inet` (ví dụ `192.168.1.23/24`).
3. Tìm IP của Pi: `sudo apt install -y nmap && nmap -sn 192.168.1.0/24`.
4. `ssh pi@<ip_cua_pi>`

## 2. Chuẩn bị Pixhawk (một lần)

1. Nạp tham số khởi đầu `src/atmo_robot/config/gazebo-atmo.parm` bằng Mission Planner /
   QGroundControl, **bỏ các dòng chỉ dành cho SITL** (`ARMING_CHECK 0`). Các dòng bắt buộc
   cho đường passthrough: `SCR_ENABLE 1`, `RC_OVERRIDE_TIME 0.5`, `MAV_GCS_SYSID 1`
   (ArduPilot ≥ 4.7; bản 4.6 dùng `SYSID_MYGCS 1`), `DISARM_DELAY 0`. Reboot.
2. Chép `src/atmo_control/lua/atmo_passthrough.lua` vào thẻ SD: `APM/scripts/`. Reboot.
   Khi nối MAVROS sẽ thấy dòng `ATMO passthrough script loaded`.
3. Hiệu chỉnh cảm biến, ESC, chiều quay motor như một quadrotor bình thường.

## 3. Driver phần cứng trên Pi (cần viết theo phần cứng của bạn)

Node `atmo_morph_drive` (gói `atmo_robot`) phát lệnh; driver nhận lệnh và phát trạng thái,
tất cả trong namespace `/atmo`:

| Hướng | Topic | Kiểu | Ý nghĩa |
|---|---|---|---|
| vào driver | `fold_left_cmd`, `fold_right_cmd` | `std_msgs/Float64` | góc servo gập (rad) |
| vào driver | `wheel_left_cmd`, `wheel_right_cmd` | `std_msgs/Float64` | tốc độ bánh (rad/s, ở bánh; motor = × 6,3) |
| ra từ driver | `joint_states` | `sensor_msgs/JointState` | `fold_left_joint`, `fold_right_joint` (encoder trục khớp), `wheel_1_joint` (bánh phải), `wheel_2_joint` (bánh trái) |

`ros2 launch atmo_robot display.launch.py demo:=false rviz:=false` phát TF của robot từ URDF.

## 4. Chạy

Terminal SSH thứ nhất, MAVROS:

```bash
source /opt/ros/humble/setup.bash
ros2 launch mavros apm.launch fcu_url:=/dev/ttyACM0:921600
```

Terminal thứ hai, driver + node gập/chạy + node nhiệm vụ:

```bash
cd ~/AerialDrivingControl && source install/setup.bash
# (chạy driver phần cứng của bạn)
ros2 run atmo_robot atmo_morph_drive.py --ros-args -r __ns:=/atmo -p phi_initial:=1.5708 -p track_scale:=<χ đo được>
ros2 run atmo_control atmo_mission --ros-args -r __ns:=/atmo \
    --params-file src/atmo_control/config/mission.yaml -p controller:=pid \
    -p kT_scale:=1.0 -p stale_timeout:=0.3
```

Các tham số cần đo lại trên robot thật (chi tiết trong [atmo_control.md](atmo_control.md)):

- `kT_scale`: treo thử, đọc lệnh u trung bình rồi đặt `kT_scale = u_hover mô hình / u đo`.
- `track_scale` (χ): chạy vòng tròn, đặt χ = ω lệnh / ω thực.
- Thu nhỏ kịch bản (`altitude`, `eight_size`, `drive1_length`, `drive2_radius`) cho vừa sân thử.

## 5. An toàn

- Lần đầu: **tháo cánh quạt**, chạy nhiệm vụ để kiểm tra thứ tự motor, chiều quay, chiều
  gập tay và chiều bánh.
- Luôn có người cầm tay điều khiển RC. Chuyển mode khác GUIDED (ví dụ `LAND`, `STABILIZE`)
  là script Lua thôi ghi đè, ArduPilot lấy lại quyền ngay. ROS ngừng gửi quá 0,5 s
  (`RC_OVERRIDE_TIME`) cũng vậy.
- Ctrl+C node `atmo_mission` khi đang bay: node trả quyền cho ArduPilot và chuyển `LAND`.
- `DISARM_DELAY 0` tắt tự disarm của ArduPilot (cần vì ROS cầm quyền từ khi còn trên đất);
  node tự disarm khi đáp xong.
