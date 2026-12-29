# Cài đặt workspace AerialDrivingControl

Ubuntu 22.04 · ROS 2 Humble · Gazebo Harmonic · ArduPilot SITL · MAVROS

Làm lần lượt từ bước 1 đến bước 8 trên máy mới. Máy đã cài ROS/Gazebo thì bắt đầu
từ bước 6. Xong bước 8 là chạy được robot bay–chạy biến hình (atmo) trong mô phỏng,
kể cả trọn nhiệm vụ chạy – bay – chạy bằng các bộ điều khiển của đề tài.

---

## 1. Cập nhật hệ thống và locale UTF-8

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

## 2. Cài ROS 2 Humble

Tham khảo: <https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>

```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository universe -y

export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools

grep -qxF "source /opt/ros/humble/setup.bash" ~/.bashrc || echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

## 3. Cài Gazebo Harmonic

Tham khảo: <https://gazebosim.org/docs/harmonic/install_ubuntu/>

```bash
sudo apt-get install -y curl lsb-release gnupg wget
sudo wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | \
  sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update
sudo apt-get install -y gz-harmonic

grep -qxF "export GZ_VERSION=harmonic" ~/.bashrc || echo "export GZ_VERSION=harmonic" >> ~/.bashrc
source ~/.bashrc
```

## 4. rosdep và thư viện phụ

Tham khảo: <https://ardupilot.org/dev/docs/ros2-gazebo.html>

```bash
sudo wget https://raw.githubusercontent.com/osrf/osrf-rosdep/master/gz/00-gazebo.list \
  -O /etc/ros/rosdep/sources.list.d/00-gazebo.list
sudo rosdep init || true      # chỉ cần một lần trên mỗi máy
rosdep update

sudo apt install -y \
  libgz-sim8-dev rapidjson-dev \
  libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl
```

## 5. Cài MAVROS

```bash
sudo apt install -y ros-humble-mavros ros-humble-mavros-extras geographiclib-tools
sudo geographiclib-get-geoids egm96-5
```

## 6. Lấy mã nguồn

```bash
git clone --recurse-submodules \
  https://github.com/trananh26/AerialDrivingControl.git ~/AerialDrivingControl

# Đã clone mà quên --recurse-submodules:
cd ~/AerialDrivingControl && git submodule update --init --recursive
```

Các thư mục `src/ardupilot`, `src/ardupilot_gazebo`, `src/ardupilot_gz`,
`src/ros_gz`, `src/sdformat_urdf` là submodule (fork của ArduPilot / Gazebo, chứa plugin
ArduPilot cho Gazebo). Mã của đề tài nằm ở `src/atmo_robot` (mô hình robot, SDF/URDF, launch,
node gập/chạy) và `src/atmo_control` (các bộ điều khiển và node nhiệm vụ).

Cài các gói ArduPilot cần:

```bash
cd ~/AerialDrivingControl/src/ardupilot
./Tools/environment_install/install-prereqs-ubuntu.sh -y
rm -f .lock-waf_linux_build
. ~/.profile
```

## 7. Build

```bash
cd ~/AerialDrivingControl
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
# Nếu python3 trên PATH là virtualenv (ví dụ PlatformIO), cần đủ module build của ROS 2:
python3 -m pip install 'empy==3.3.4' pexpect catkin_pkg lark pytest
colcon build --packages-up-to atmo_robot atmo_control --symlink-install
source install/setup.bash
```

Build lần đầu mất khá lâu (ArduPilot SITL). Sau đó, sửa gói nào chỉ cần build lại gói đó,
ví dụ `colcon build --packages-select atmo_robot`.

Nếu lỗi `you need to install empy ...` hoặc `you need to install pexpect ...` khi build
`ardupilot_sitl`, nguyên nhân là `./waf` dùng `#!/usr/bin/env python3` nhưng interpreter
đầu tiên trên PATH thiếu module. Cài các module trên cho interpreter đó, hoặc build với
`PATH=/usr/bin:/bin:/opt/ros/humble/bin colcon build ...` (Python hệ thống đã có
`python3-empy`, `python3-pexpect`). `src/ardupilot/Tools/ros2/ardupilot_sitl/CMakeLists.txt`
của fork cũng đã tự chọn interpreter có đủ `em` và `pexpect` để gọi `waf`.

Mỗi terminal mới đều cần:

```bash
source /opt/ros/humble/setup.bash
source ~/AerialDrivingControl/install/setup.bash
```

## 8. Chạy mô phỏng

Hướng dẫn chi tiết từng bước: [HUONG_DAN_CHAY.md](HUONG_DAN_CHAY.md).

| Muốn | Lệnh | Hướng dẫn chi tiết |
|---|---|---|
| Robot trong Gazebo, tự điều khiển tay (gập, chạy, bay bằng ArduPilot) | `ros2 launch atmo_robot atmo_runway.launch.py` | [atmo_robot.md](atmo_robot.md) |
| Trọn nhiệm vụ chạy – bay – chạy bằng bộ điều khiển của đề tài | `ros2 launch atmo_control sim_mission.launch.py controller:=pid` | [atmo_control.md](atmo_control.md) |
| So sánh nhanh 7 bộ điều khiển, không cần Gazebo | `ros2 run atmo_control offline_sim` | [atmo_control.md](atmo_control.md) |

Launch mở Gazebo, ArduCopter SITL, MAVROS (`/mavros`) và cầu nối ROS–Gazebo. Đợi khoảng
30 s tới khi EKF dùng được GPS (trong log có dòng `EKF3 IMU0 is using GPS`) rồi mới arm.

Thêm `use_gz_sim_gui:=false` để chạy không có giao diện (máy yếu, chạy qua SSH).

### Kiểm tra nhanh robot bay–chạy

Terminal thứ hai:

```bash
# gập từ bay sang chạy (0 → 90°)
ros2 topic pub --once /atmo/phi_ref std_msgs/msg/Float64 "{data: 1.5708}"
# chạy tới 0,5 m/s
ros2 topic pub -r 10 /atmo/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
# mở về cấu hình bay
ros2 topic pub --once /atmo/phi_ref std_msgs/msg/Float64 "{data: 0.0}"
```

Cất cánh bằng MAVProxy/QGroundControl (UDP 14550) hoặc MAVROS: `GUIDED` → arm → takeoff.

## Lỗi hay gặp

| Hiện tượng | Cách xử lý |
|---|---|
| `ros2` hoặc `gz` không có lệnh | `source ~/.bashrc` và source lại workspace |
| Gazebo lên nhưng SITL báo `No JSON sensor message received` liên tục | Còn Gazebo/SITL cũ giữ cổng 9002. Tắt hết (`pgrep -a "gz\|arducopter"`) rồi launch lại |
| Không tìm thấy `model://atmo` | Chưa source `install/setup.bash` sau khi build `atmo_robot` |
| Không arm được ở GUIDED | Chờ EKF có GPS (~30 s sau khi launch) |
| Mô phỏng chạy giật, MAVROS nhận tin trùng/lẻ tẻ | Còn `mavproxy.py` của lần chạy trước (launch bị tắt đột ngột không dọn hết). Kiểm tra `pgrep -fa mavproxy` và tắt hết |
| `atmo_mission` báo ABORT "mất dữ liệu trạng thái" | Như trên, hoặc máy quá tải; tăng `stale_timeout` trong `config/mission.yaml` |
