# Hướng dẫn chạy mô phỏng robot bay–chạy, từng bước

Máy đã cài xong theo [ROS2_Gazebo_ArduPilot_Setup.md](ROS2_Gazebo_ArduPilot_Setup.md).
Tài liệu này nói rõ mở mấy terminal, gõ gì ở đâu, thấy gì thì là đúng.

| Bạn muốn | Làm theo |
|---|---|
| Xem robot tự chạy trọn nhiệm vụ, một lệnh | [Cách A](#cách-a-một-lệnh-một-terminal) |
| Theo dõi, thay bộ điều khiển, chạy lại nhiều lần không phải mở lại Gazebo | [Cách B](#cách-b-tách-terminal-khuyên-dùng-khi-thử-nghiệm) |
| Hiểu những gì hiện trên RViz | [Xem trên RViz](#xem-trên-rviz) |
| Tự tay gập tay, lái bánh | [Cách C](#cách-c-tự-gập-tay-và-lái-bánh-bằng-tay) |
| So sánh bộ điều khiển nhanh, không cần Gazebo | [Cách D](#cách-d-so-sánh-nhanh-không-cần-gazebo) |

---

## Bước 0. Build (lần đầu, và mỗi khi sửa code)

Mở **một terminal** (Ctrl+Alt+T):

```bash
cd ~/AerialDrivingControl
source /opt/ros/humble/setup.bash
colcon build --packages-select atmo_robot atmo_control
```

Lần đầu tiên trên máy mới thì build đủ theo hướng dẫn cài đặt (có ArduPilot, mất lâu hơn).
Thấy `Summary: 2 packages finished` là xong. Terminal này đóng được.

**Quy tắc cho mọi terminal mở sau:** luôn chạy hai dòng sau trước khi gõ lệnh khác

```bash
cd ~/AerialDrivingControl
source install/setup.bash
```

(`source /opt/ros/humble/setup.bash` đã có trong `~/.bashrc` theo hướng dẫn cài đặt;
nếu báo `ros2: command not found` thì chạy thêm dòng đó.)

Phải đứng ở `~/AerialDrivingControl` khi mở mô phỏng: ArduPilot SITL đọc script Lua
từ `./scripts/` và lưu tham số vào `./eeprom.bin` của thư mục đang đứng.

---

## Cách A. Một lệnh, một terminal

### A1. Terminal 1: chạy

```bash
cd ~/AerialDrivingControl
source install/setup.bash
ros2 launch atmo_control sim_mission.launch.py controller:=pid
```

Đổi `pid` thành `smc`, `adrc`, `rbf_adrc`, `fuzzy_adrc`, `fuzzy_smc` hoặc `rbf_smc`.
Máy yếu thì thêm `gui:=false` (không mở cửa sổ Gazebo, chạy nhanh hơn; vẫn xem trên RViz).
Không cần RViz thì thêm `rviz:=false`.

### A2. Những gì sẽ thấy

1. Cửa sổ **Gazebo** mở ra (khoảng 5–10 s), robot đứng trên đường băng ở dạng chạy
   (tay gập 90°). Muốn camera bám robot: chuột phải vào robot → **Follow**.
   Cùng lúc cửa sổ **RViz** mở: robot, quỹ đạo dự định (xanh lá), đường đi thực (xanh dương),
   điểm tham chiếu (vàng) và pha hiện tại; xem [mục RViz](#xem-trên-rviz).
2. Terminal in rất nhiều log. Những dòng cần để ý (có chữ `atmo_mission`):

   | Thời điểm | Dòng log | Robot làm gì |
   |---|---|---|
   | ~10–30 s | `Sẵn sàng: mặt đất z = …` | ArduPilot đã có vị trí (EKF dùng GPS) |
   | | `[WAIT → DRIVE1] chạy thẳng 2.0 m` | chạy thẳng trên bánh |
   | | `[DRIVE1 → UNFOLD] mở tay về 45°` | dừng, mở tay |
   | | `[ARM → SPINUP] …` | cánh quạt quay |
   | | `[SPINUP → FLY] rời đất ở u = 0.61…` | cất cánh, mở tay về 0°, lên 2 m |
   | | (≈ 20 s) | bay hình số 8 |
   | | `hạ độ cao, gập φ → 50°` | hạ, gập tay dần |
   | | `[FLY → LAND] chạm đất` → `[LAND → FOLD]` | đáp, tắt cánh, gập về 90° |
   | | `[FOLD → DRIVE2] chạy vòng tròn` | chạy một vòng tròn R = 1 m |
   | ~70–90 s | `[DRIVE2 → DONE] xong nhiệm vụ` | |
   | | `Đã lưu log: /home/…/AtmoLogs/pid_…` | |

   Lọc chỉ các dòng này: chạy lệnh với `2>&1 | grep --line-buffered atmo_mission`.

3. Nếu thấy `ABORT ở pha …: <lý do>`: nhiệm vụ dừng an toàn; xem mục [Lỗi hay gặp](#lỗi-hay-gặp).

### A3. Tắt

Thấy `Đã lưu log` thì bấm **Ctrl+C** ở Terminal 1, chờ khoảng 5 s cho mọi thứ tắt hết.

Nếu lỡ đóng terminal khi mô phỏng đang chạy, hoặc lần chạy sau báo lỗi lạ (trùng cổng,
robot giật, MAVROS lẫn tin), thì tắt sạch mọi tiến trình mô phỏng còn sót:

```bash
ros2 run atmo_control kill_sim
```

Lệnh in ra các tiến trình đã tắt (Gazebo, ArduPilot, MAVProxy, MAVROS, bridge, RViz của
robot…). **Lệnh tắt mọi phiên mô phỏng robot bay–chạy đang chạy trên máy**, kể cả phiên ở
terminal khác: chỉ chạy khi không còn dùng phiên nào.

### A4. Xem kết quả

```bash
ros2 run atmo_control plot_log
```

In chỉ tiêu (sai số bay, góc nghiêng, lệch khi chạy đất) và lưu hình
`~/AtmoLogs/<tên lần chạy>/mission.png` (mở bằng trình xem ảnh). Xem
[mục 8 của atmo_control.md](atmo_control.md#8-kết-quả) để biết đọc các số này.

---

## Cách B. Tách terminal (khuyên dùng khi thử nghiệm)

Mô phỏng chạy riêng và **để nguyên**; node nhiệm vụ chạy ở terminal khác. Thay bộ điều
khiển hay tham số chỉ cần chạy lại terminal nhiệm vụ (robot phải đứng yên trên đất, xem B6).

```
┌ Terminal 1 ─ mô phỏng ──────┐  ┌ Terminal 2 ─ RViz ───────────┐
│ Gazebo + ArduPilot + MAVROS │  │ robot, quỹ đạo, tham chiếu   │
│ + node gập/chạy             │  │ (cửa sổ RViz)                │
└─────────────────────────────┘  └──────────────────────────────┘
┌ Terminal 3 ─ nhiệm vụ ──────┐  ┌ Terminal 4 ─ theo dõi/kết quả┐
│ atmo_mission (bộ điều khiển)│  │ ros2 topic echo, plot_log    │
│ in các pha, lưu log         │  │                              │
└─────────────────────────────┘  └──────────────────────────────┘
```

Mở 4 terminal (Ctrl+Shift+T để thêm tab, hoặc chia cửa sổ nếu dùng Terminator/tmux).
Ở **mỗi** terminal chạy trước:

```bash
cd ~/AerialDrivingControl
source install/setup.bash
```

### B1. Terminal 1: mở mô phỏng

```bash
mkdir -p scripts && cp install/atmo_control/share/atmo_control/lua/atmo_passthrough.lua scripts/
ros2 launch atmo_robot atmo_runway.launch.py phi0:=1.5708 z:=0.2 track_scale:=3.2
```

- Dòng 1 chép script Lua cho ArduPilot (Cách A tự làm việc này). Chỉ cần làm lại khi
  sửa `src/atmo_control/lua/atmo_passthrough.lua`.
- `phi0:=1.5708 z:=0.2`: robot xuất hiện ở dạng chạy (tay gập 90°), cao 0,2 m.
- `track_scale:=3.2`: hệ số bù trượt khi rẽ đo được trên Gazebo.
- Thêm `use_gz_sim_gui:=false` nếu không cần cửa sổ Gazebo (đã có RViz để xem).

**Đúng khi:** Gazebo mở, robot đứng trên bánh, trong log có dòng
`ATMO passthrough script loaded`. Chờ thêm khoảng 20–30 s cho ArduPilot lấy GPS
(log có `EKF3 IMU0 is using GPS`). Không cần đợi hẳn: node nhiệm vụ tự chờ.

### B2. Terminal 2: mở RViz

```bash
ros2 launch atmo_control rviz.launch.py
```

Xem [mục RViz](#xem-trên-rviz) để biết từng thứ trên màn hình. Mở trước hay sau B3 đều được;
đóng RViz (hoặc Ctrl+C) không ảnh hưởng mô phỏng.

### B3. Terminal 3: chạy nhiệm vụ

```bash
ros2 run atmo_control atmo_mission --ros-args -r __ns:=/atmo \
    --params-file src/atmo_control/config/mission.yaml -p controller:=pid
```

Terminal này chỉ in các dòng của nhiệm vụ (như bảng ở A2), dễ theo dõi. Node tự kết thúc
khi in `Đã lưu log`.

Đổi kịch bản ngay trên dòng lệnh bằng `-p tên:=giá_trị`, ví dụ bay treo 5 s thay cho
hình số 8 và bỏ chạy vòng tròn:

```bash
ros2 run atmo_control atmo_mission --ros-args -r __ns:=/atmo \
    --params-file src/atmo_control/config/mission.yaml -p controller:=adrc \
    -p flight_path:=hover -p hover_time:=5.0 -p drive2_radius:=0.0
```

Các tham số khác (độ cao, kích thước hình số 8, quãng chạy, tốc độ…) xem trong
`src/atmo_control/config/mission.yaml`, mỗi dòng có chú thích.

**Dừng giữa chừng:** Ctrl+C ở Terminal 3. Đang bay thì node trả quyền cho ArduPilot và
chuyển LAND (robot tự hạ); đang trên đất thì tắt cánh.

### B4. Terminal 4: theo dõi (tùy chọn)

Chạy khi Terminal 3 đang chạy:

```bash
ros2 topic echo /atmo/mission_phase              # pha hiện tại
ros2 topic echo /atmo/phi                        # góc gập φ (rad)
ros2 topic echo /mavros/local_position/pose      # vị trí, hướng
ros2 topic hz /mavros/local_position/pose        # phải ~50 Hz; tụt nhiều là máy quá tải
```

Ctrl+C để dừng từng lệnh.

### B5. Terminal 4: xem kết quả sau mỗi lần chạy

```bash
ros2 run atmo_control plot_log                       # lần mới nhất
ros2 run atmo_control plot_log --list                # liệt kê các lần chạy
ros2 run atmo_control plot_log --compare ~/AtmoLogs/pid_… ~/AtmoLogs/adrc_…
```

`--compare` lưu `~/AtmoLogs/compare.png`: quỹ đạo số 8 và sai số của các lần chạy chồng lên nhau.

### B6. Chạy lần tiếp theo

Sau `Đã lưu log`, robot đứng trên đất ở dạng chạy, cánh đã tắt. Chạy lại lệnh B3 (có thể
đổi `controller`) ngay ở Terminal 3; Terminal 1, 2 để nguyên. Robot bắt đầu từ chỗ đang
đứng; RViz tự xóa đường đi cũ khi nhiệm vụ mới bắt đầu.

Nên mở lại mô phỏng (Ctrl+C Terminal 1, rồi chạy lại B1) khi: lần trước bị `ABORT` lúc
đang bay, robot bị lật, hoặc robot đã đi xa khỏi đường băng.

### B7. Tắt hết

Ctrl+C ở Terminal 3 (nếu còn chạy), Terminal 2, rồi Terminal 1, chờ ~5 s, kiểm tra như A3.

---

## Xem trên RViz

Cách A tự mở RViz (tắt bằng `rviz:=false`); Cách B mở ở B2. Có thể mở RViz riêng bất cứ
lúc nào mô phỏng đang chạy: `ros2 launch atmo_control rviz.launch.py`.

| Trên màn hình | Ý nghĩa |
|---|---|
| Robot 3D | Mô hình URDF; tay gập, bánh, cánh chuyển động theo Gazebo |
| Đường **xanh lá** | Quỹ đạo dự định của pha hiện tại: đường chạy thẳng, quỹ đạo bay (leo – số 8 – hạ), vòng tròn chạy đất |
| Đường **xanh dương** | Đường robot đã đi thật |
| Chấm **vàng** + vạch nối | Điểm tham chiếu bộ điều khiển đang bám; vạch nối là sai số |
| Chữ phía trên robot | Pha, góc gập φ, độ cao, sai số tới điểm tham chiếu (mm). Viết không dấu (`CHAY DAT`, `MO TAY`, `BAY`, `DAP`, `GAP TAY`, `XONG`, `phi = 50 do`) vì font của RViz chỉ có ký tự ASCII |
| Lưới, trục RGB | Mặt đất (ô 0,5 m), gốc hệ `map` (nơi ArduPilot khởi động EKF) |

Camera mặc định bám robot. Kéo chuột trái để xoay, chuột giữa (hoặc Shift + trái) để dời,
lăn chuột để phóng to. Bỏ bám: panel **Views** → đổi **Target Frame** thành `map`.
Bật/tắt từng lớp ở panel **Displays** bên trái.

Mọi thứ vẽ trong hệ tọa độ của ArduPilot (MAVROS `map`), là hệ mà bộ điều khiển dùng,
nên vị trí có thể lệch vài cm so với Gazebo (sai số ước lượng của EKF). Đó là đúng:
RViz cho thấy những gì bộ điều khiển "nhìn thấy".

---

## Cách C. Tự gập tay và lái bánh bằng tay

Không dùng bộ điều khiển bay của đề tài; để kiểm tra cơ cấu gập và chạy đất.

**Terminal 1:** mở mô phỏng như B1 (không cần dòng chép Lua). Muốn xem trên RViz thì mở thêm B2.

**Terminal 2:**

```bash
# gập tay về dạng chạy (90°) — robot đã ở 90° nếu mở với phi0:=1.5708
ros2 topic pub --once /atmo/phi_ref std_msgs/msg/Float64 "{data: 1.5708}"

# chạy tới 0,3 m/s và rẽ trái 0,5 rad/s (gửi liên tục; Ctrl+C là dừng gửi → robot dừng)
ros2 topic pub -r 10 /atmo/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.5}}"

# mở tay về 45°, rồi về dạng bay 0°
ros2 topic pub --once /atmo/phi_ref std_msgs/msg/Float64 "{data: 0.785}"
ros2 topic pub --once /atmo/phi_ref std_msgs/msg/Float64 "{data: 0.0}"
```

`cmd_vel` chỉ có tác dụng khi φ ≥ 57° (tay đủ gập để bánh chạm đất). Khi đứng trên bánh,
node gập tự lắc thân để gỡ ma sát lúc gập/mở (tham số `ground_fold_assist`, xem
[atmo_robot.md](atmo_robot.md)).

---

## Cách D. So sánh nhanh, không cần Gazebo

Một terminal:

```bash
cd ~/AerialDrivingControl && source install/setup.bash
ros2 run atmo_control offline_sim                       # 7 bộ, có nhiễu, mất ~2–3 phút
ros2 run atmo_control offline_sim --ideal               # không nhiễu
ros2 run atmo_control offline_sim -c pid rbf_smc --plot # chọn bộ, vẽ hình
```

In bảng sai số (RMS, max, lúc bay số 8, lúc gập tay) cho từng bộ. Dùng để thử hệ số
trước khi chạy Gazebo; hệ số mỗi bộ nằm ở đầu `src/atmo_control/atmo_control/<bộ>/controller.py`
(sửa xong build lại như Bước 0).

---

## Lỗi hay gặp

| Hiện tượng | Nguyên nhân, cách xử lý |
|---|---|
| `Package 'atmo_control' not found` | Chưa `source install/setup.bash` ở terminal này, hoặc chưa build (Bước 0) |
| Terminal nhiệm vụ đứng ở chờ, không in `Sẵn sàng` | Terminal 1 chưa chạy, hoặc ArduPilot chưa có GPS: chờ thêm 30 s. Kiểm tra `ros2 topic hz /mavros/local_position/pose` |
| `ABORT … mất dữ liệu trạng thái` | Máy quá tải hoặc còn tiến trình sót từ lần trước. Tắt hết (`ros2 run atmo_control kill_sim`), chạy lại với `gui:=false` / `use_gz_sim_gui:=false`. Vẫn bị thì tăng `-p stale_timeout:=2.0` |
| `ABORT … không chuyển được GUIDED / arm` | ArduPilot chưa sẵn sàng hoặc còn MAVProxy sót từ lần trước. Tắt hết (A3), mở lại, chờ có `EKF3 IMU0 is using GPS` rồi chạy lại node nhiệm vụ |
| `ABORT … không rời đất` | Script Lua chưa nạp: Terminal 1 không có dòng `ATMO passthrough script loaded`. Kiểm tra đã đứng ở `~/AerialDrivingControl` và có `scripts/atmo_passthrough.lua` (B1 dòng 1) |
| Gazebo báo `No JSON sensor message received` liên tục | Còn Gazebo/ArduPilot cũ giữ cổng. `ros2 run atmo_control kill_sim` rồi mở lại |
| Sửa `src/atmo_robot/config/gazebo-atmo.parm` mà không có tác dụng | ArduPilot giữ tham số cũ trong `eeprom.bin`. Tắt mô phỏng, `rm eeprom.bin`, build `atmo_robot`, mở lại |
| Robot không rẽ đủ khi chạy vòng tròn | Thiếu `track_scale:=3.2` khi mở bằng `atmo_runway.launch.py` (mặc định 1,0) |
| RViz không thấy robot, báo `No transform from [base_link] to [map]` | Chưa có `/mavros/local_position/pose`: ArduPilot chưa có GPS (chờ 30 s) hoặc mô phỏng chưa chạy |
| RViz thấy robot nhưng tay/bánh nằm ở gốc, mục Robot báo đỏ | Chưa có `/atmo/joint_states` từ Gazebo (mô phỏng chưa lên hẳn), hoặc node `atmo_viz` không chạy (xem log của terminal RViz) |
| RViz có robot nhưng không có đường xanh lá | Đường dự định chỉ có khi node nhiệm vụ đang chạy |
