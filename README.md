# AerialDrivingControl

Workspace ROS 2 Humble + Gazebo Harmonic + ArduPilot SITL cho **robot bay–chạy biến hình**
(giải pháp B, bản 2 kg): hai tay gập bằng servo, mỗi tay hai bánh kiêm vành chắn cánh
quạt 6 inch. Gập φ = 0° để bay như quadrotor, φ = 90° để chạy trên đất như xe vi sai.

Thiết kế (bản vẽ, trang 3D, báo cáo mô hình hóa): [doc/thiet_ke/](doc/thiet_ke/).

## Đọc gì trước

| Bạn muốn | Đọc |
|---|---|
| Cài đặt máy, build workspace | [doc/ROS2_Gazebo_ArduPilot_Setup.md](doc/ROS2_Gazebo_ArduPilot_Setup.md) |
| **Chạy mô phỏng từng bước: mở terminal nào, gõ gì, thấy gì** | [doc/HUONG_DAN_CHAY.md](doc/HUONG_DAN_CHAY.md) |
| Mô hình robot: SDF, URDF, gập, chạy, thông số | [doc/atmo_robot.md](doc/atmo_robot.md) |
| Bộ điều khiển (PID, SMC, ADRC, RBF-ADRC, fuzzy-ADRC, fuzzy-SMC, RBF-SMC) và nhiệm vụ chạy – bay – chạy | [doc/atmo_control.md](doc/atmo_control.md) |
| Quy ước khi dựng mô hình Gazebo cho ArduPilot (IMU, lực đẩy, PID) | [doc/GHI_CHU_MO_HINH_GAZEBO.md](doc/GHI_CHU_MO_HINH_GAZEBO.md) |
| Chạy trên phần cứng thật (Raspberry Pi + Pixhawk) | [doc/Fly_with_real_board.md](doc/Fly_with_real_board.md) |

## Bắt đầu nhanh

```bash
cd ~/AerialDrivingControl
source /opt/ros/humble/setup.bash
colcon build --packages-up-to ardupilot_gz_bringup atmo_robot atmo_control
source install/setup.bash

# trọn nhiệm vụ: chạy 2 m → cất cánh → bay hình số 8 → đáp → chạy vòng tròn
ros2 launch atmo_control sim_mission.launch.py controller:=pid

# so sánh nhanh 7 bộ điều khiển, không cần Gazebo
ros2 run atmo_control offline_sim
```

## Cấu trúc

| Thư mục | Nội dung |
|---|---|
| `src/atmo_robot/` | Mô hình robot: SDF, URDF, mesh, tham số ArduPilot, launch Gazebo, node gập/chạy `atmo_morph_drive` |
| `src/atmo_control/` | Bộ điều khiển: mỗi luật một thư mục con (`pid/`, `smc/`, `adrc/`, `rbf_adrc/`, `fuzzy_adrc/`, `fuzzy_smc/`, `rbf_smc/`), phần dùng chung trong `common/`, công cụ trong `tools/`, script Lua trong `lua/` |
| `src/ardupilot`, `src/ardupilot_gazebo`, `src/ardupilot_gz`, … | Submodule (fork): ArduPilot, plugin ArduPilot cho Gazebo, launch SITL |
| `doc/` | Tài liệu; `doc/thiet_ke/` là tài liệu thiết kế |
| `ros2_gz.repos` | Danh sách repo cho `vcs import` của cách cài cũ; nay dùng submodule (xem hướng dẫn cài đặt) |
