# Master Workspace Guide — AerialDrivingControl

Tài liệu kiến trúc tổng thể để đọc hiểu / onboarding. Mọi chi tiết bám theo file và
symbol thực tế trong repo; chỗ không tìm thấy căn cứ được đánh dấu
`[Chưa xác định trong workspace]`.

Quy ước: đường dẫn tính từ gốc workspace. Tài liệu song ngữ Việt–Anh như code gốc
(docstring và comment trong source là tiếng Việt).

---

## 1. Master Architecture & Mental Model

### 1.1 Bản chất hệ thống

**atmo** là một robot lai **bay–chạy**: 4 cánh quadrotor gắn ở đầu 2 tay gập; mỗi tay
mang 2 vành bánh xe. Một góc gập φ duy nhất biến đổi robot:


| φ   | Cấu hình                    | Bánh                           | Cánh                             |
| --- | --------------------------- | ------------------------------ | -------------------------------- |
| 0   | bay (quadrotor)             | nằm ngang trong mặt phẳng thân | hướng lên (lực đẩy theo +z thân) |
| π/2 | chạy (xe vi sai skid-steer) | chạm đất, trục quay thẳng đứng | nằm ngang, gần như mất lực đẩy   |


Toàn bộ hệ là ba tầng phần mềm + một tầng mô hình vật lý, đóng trên ROS 2 Humble,
Gazebo Harmonic và ArduPilot SITL:

1. **Mô hình vật lý / hình học** (`atmo_robot`): SDF cho Gazebo, URDF cho ROS, mesh, tham số ArduCopter.
2. **Firmware / SITL** (ArduPilot + `ArduPilotPlugin` của Gazebo + Lua script): cảm biến, EKF, an toàn, cổng PWM.
3. **Middleware / bridge** (`ros_gz`, `ardupilot_gz_bringup`, MAVROS): chuyển dữ liệu Gazebo ⇄ ROS ⇄ MAVLink.
4. **Control / logic** (`atmo_control`, `atmo_morph_drive`): 7 luật bay, máy trạng thái nhiệm vụ, bám đất, biến hình.
5. **Tooling** (`offline_sim`, `plot_log`, `viz_node`, `kill_sim`, `gen_atmo_model`): mô phỏng ngoài ROS, phân tích log, trực quan, sinh mô hình.



### 1.2 Mô hình tư duy cốt lõi

- **SDF cơ khí là nguồn chân lý hình học; URDF chỉ cho TF/RViz.** `AtmoModel`
  (`atmo_control/common/model.py`) đọc `atmo_robot/models/atmo_base/model.sdf` và tính
  `m, c(φ), I_G(φ), r_i, n_i, B_u(φ)` cho từng φ. `urdf/atmo.urdf` do generator sinh ra
  chỉ dùng cho `robot_state_publisher`/RViz/MATLAB.
- **ROS cầm quyền motor khi bay, ArduPilot chỉ làm EKF + an toàn.** Bộ điều khiển bay
tính lệnh u cho 4 cánh, đổi ra PWM, gửi qua RC override CH9..12; Lua trong ArduPilot
ghi thẳng ra SERVO1..4. ArduPilot không tham gia tính toán bay khi CH13 bật.
- **Phân bổ phụ thuộc φ.** Không có "motor mixer" cố định: ma trận `B_u(φ)` được tính lại theo góc gập đo được, nên cùng một luật dùng cho mọi φ.
- **Hai vòng cho chạy đất.** Kanayama (vòng ngoài, hình học quỹ đạo) + vòng trong tốc độ quay dùng gyro, vì cơ cấu quay có quán tính τ ≈ 0,3–0,4 s trên Gazebo.
- **Gập φ khi đứng trên đất là điểm khó cơ học.** Điểm chạm trượt ngang; ma sát tĩnh hãm cơ cấu ở ~45°. Giải pháp: lăn bánh tới–lui (`roll`) và/hoặc đỡ trọng lượng bằng lực đẩy (`thrust`).



### 1.3 Các tầng trách nhiệm


| Tầng                | Thành phần                                                                                                                     | Trách nhiệm                                                  |
| ------------------- | ------------------------------------------------------------------------------------------------------------------------------ | ------------------------------------------------------------ |
| Hardware / model    | `atmo_robot/models/*/model.sdf`, `urdf/atmo.urdf`, `meshes/*.stl`                                                              | Hình học, khối lượng, quán tính, cảm biến, actuator mô phỏng |
| Firmware / SITL     | ArduPilot (`src/ardupilot`), `ArduPilotPlugin` (`src/ardupilot_gazebo`), `lua/atmo_passthrough.lua`, `config/gazebo-atmo.parm` | EKF, an toàn, arming, cổng PWM, tham số khung Quad-X         |
| Middleware / bridge | `src/ros_gz`, `src/ardupilot_gz`, `config/atmo_bridge.yaml`, MAVROS                                                            | Chuyển bản tin Gazebo ⇄ ROS, ROS ⇄ MAVLink                   |
| Control / logic     | `atmo_control/*`, `atmo_robot/scripts/atmo_morph_drive.py`                                                                     | Luật bay, máy trạng thái nhiệm vụ, bám đất, gập/chạy         |
| Tooling             | `atmo_control/tools/*`, `atmo_robot/tools/gen_atmo_model.py`                                                                   | Mô phỏng offline, vẽ log, RViz, sinh mô hình                 |




### 1.2 Sơ đồ quan hệ tổng thể

```mermaid
flowchart TB
  subgraph GEN["Sinh mô hình (offline, chạy tay)"]
    P["P dict + CUM<br/>gen_atmo_model.py"]
  end
  subgraph REPO["atmo_robot (mô hình)"]
    SDF["models/atmo_base/model.sdf<br/>(cơ khí + cảm biến)"]
    SDFA["models/atmo/model.sdf<br/>(+ servo + motor bánh)"]
    SDFAP["models/atmo_with_ardupilot/model.sdf<br/>(+ LiftDrag + ArduPilotPlugin)"]
    URDF["urdf/atmo.urdf"]
    STL["models/atmo/meshes/*.stl"]
    PARM["config/gazebo-atmo.parm"]
    BRIDGE["config/atmo_bridge.yaml"]
  end
  subgraph SIM["Mô phỏng"]
    GZ["Gazebo Harmonic"]
    AP["ArduPilot SITL<br/>(ArduCopter)"]
    LUA["atmo_passthrough.lua"]
    MAVROS["MAVROS"]
    BR["ros_gz_bridge"]
  end
  subgraph CTRL["Điều khiển"]
    MN["atmo_mission<br/>(mission_node.py)"]
    REG["registry.py<br/>7 luật bay"]
    MODEL["AtmoModel<br/>(đọc SDF atmo_base)"]
    MD["atmo_morph_drive"]
    GT["GroundTracker"]
  end
  subgraph TOOL["Tooling"]
    OS["offline_sim"]
    PL["plot_log"]
    VZ["viz_node"]
  end
  P --> SDF & SDFA & SDFAP & URDF & STL
  SDF --> SDFA
  SDFA --> SDFAP
  SDFAP --> GZ
  URDF --> VZ
  PARM --> AP
  LUA --> AP
  GZ <--> BR
  BR --> MAVROS
  MAVROS <--> AP
  GZ -- "joint states, odometry, imu" --> BRIDGE
  AP -- "MAVLink" --> MAVROS
  MAVROS -- "local_position, imu, state" --> MN
  MN -- "rc/override CH9..13" --> AP
  AP -- "SERVO1..4 (qua Lua)" --> GZ
  MN -- "phi_ref, cmd_vel" --> MD
  MD -- "fold/wheel cmd" --> GZ
  GZ -- "phi (từ joint_states)" --> MN & MD
  REG --> MN
  MODEL --> REG
  GT --> MN
  MN --> LOG["~/AtmoLogs/*/log.csv"]
  LOG --> PL
  MN -- "planned_path, reference, phase" --> VZ
  MODEL --> OS
  REG --> OS
```



---



## 2. Bản đồ cây thư mục & vai trò từng thành phần

Bỏ qua `build/`, `install/`, `log/`, `.git/`. Các submodule được liệt kê ở mức gói site-package
(vai trò), chi tiết bên trong là upstream.

```
AerialDrivingControl/
├── README.md                  giới thiệu, bảng "đọc gì trước", bắt đầu nhanh
├── .gitmodules                khai báo 7 submodule fork dưới src/
├── ros2_gz.repos              danh sách repo cho cách cài cũ (vcs import)
├── Mo_hinh_hoa_robot_bay_chay.docx   báo cáo mô hình hóa (bản gốc)
├── doc/
│   ├── atmo_control.md        thiết kế gói điều khiển (chương 4 báo cáo)
│   ├── atmo_robot.md          mô hình robot, quy ước, topic
│   ├── GHI_CHU_MO_HINH_GAZEBO.md  quy ước dựng mô hình Gazebo cho ArduPilot
│   ├── HUONG_DAN_CHAY.md      hướng dẫn chạy từng bước
│   ├── ROS2_Gazebo_ArduPilot_Setup.md  cài đặt máy/build
│   ├── Fly_with_real_board.md  triển khai trên Pi + Pixhawk
│   └── thiet_ke/             bản vẽ, STL, trang 3D HTML, báo cáo PDF/DOCX
│
└── src/
    ├── atmo_robot/           [core active] gói ament_cmake: mô hình + node biến hình
    ├── atmo_control/         [core active] gói ament_python: điều khiển + nhiệm vụ + tool
    ├── ardupilot/            [submodule] fork ArduPilot (firmware, SITL)
    ├── ardupilot_gazebo/     [submodule] plugin ArduPilot cho Gazebo (ArduPilotPlugin)
    ├── ardupilot_gz/         [submodule] bringup/description/gazebo cho SITL
    ├── ros_gz/               [submodule] bridge/sim ROS ⇄ Gazebo
    └── sdformat_urdf/        [submodule] chuyển SDF → URDF cho robot_state_publisher
```



### 2.1 `src/atmo_robot/` — mô hình và node biến hình


| Thành phần                             | Trách nhiệm                                                                                                                    | Upstream → downstream                                                        | Phân loại                                    |
| -------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------ | ---------------------------------------------------------------------------- | -------------------------------------------- |
| `tools/gen_atmo_model.py`              | **Nguồn duy nhất của thông số**: dict `P`, `CUM`, tính phụ trợ; sinh SDF, URDF, STL                                            | → ghi `models/`**, `urdf/atmo.urdf`                                          | core active (generator)                      |
| `models/atmo_base/model.sdf`           | Tầng cơ khí: khâu, khớp gập/bánh/cánh, va chạm, cảm biến (IMU/GPS/baro/mag)                                                     | ← gen; → `models/atmo`; `AtmoModel`                                          | generated/artifact                           |
| `models/atmo/model.sdf`                | `<include merge>` atmo_base + servo gập (`JointPositionController`), motor bánh (`JointController`)                            | ← gen; → `atmo_with_ardupilot`                                                | generated/artifact                           |
| `models/atmo_with_ardupilot/model.sdf` | `include merge` của `atmo`, + LiftDrag, ArduPilotPlugin, JointStatePublisher, OdometryPublisher                                | ← gen; → `robots/atmo.launch.py`                                             | generated/artifact                           |
| `models/atmo/meshes/*.stl`             | Vành bánh, vành răng, đai Ω (hiển thị)                                                                                         | ← gen; → SDF/URDF                                                            | generated/artifact                           |
| `urdf/atmo.urdf`                       | Mô tả cơ khí cho ROS/RViz/MATLAB/PyBullet — **không** dùng cho Gazebo/SITL hay `AtmoModel`                                      | ← gen; → `robot_state_publisher`, `display.launch.py`                        | generated/artifact                           |
| `config/gazebo-atmo.parm`              | Tham số ArduCopter Quad-X, PID tư thế quy đổi, passthrough (`SCR_ENABLE`, `RC_OVERRIDE_TIME`, `MAV_GCS_SYSID`, `DISARM_DELAY`) | → ArduPilot SITL                                                             | config/param                                 |
| `config/atmo_bridge.yaml`              | Ánh xạ topic Gazebo ⇄ ROS (clock, joint_states, odometry, tf, imu, pressure, fold/wheel cmd)                                   | ← `robot.launch.py`; → `ros_gz_bridge`                                       | bridge/adapter                               |
| `config/atmo.rviz`                     | Cấu hình RViz cho `display.launch.py`                                                                                          | → rviz2                                                                      | config/param                                 |
| `launch/atmo_runway.launch.py`         | Mở Gazebo server/GUI + robot trên world `runway`                                                                               | → `robots/atmo.launch.py`                                                    | core active                                  |
| `launch/robots/atmo.launch.py`         | Ghép tầng `atmo_with_ardupilot` + `atmo` (inline include), thay tên robot/cổng SITL/φ0, gọi `robot.launch.py` của bringup; chạy `atmo_morph_drive` | → `ardupilot_gz_bringup`, `atmo_morph_drive`                                 | bridge/adapter                               |
| `launch/display.launch.py`             | RViz + `robot_state_publisher` từ URDF (+ demo joint_states)                                                                   | → rviz2, `atmo_urdf_demo.py`                                                 | core active (dev)                            |
| `scripts/atmo_morph_drive.py`          | Node `/atmo`: quỹ đạo gập φ bậc 5, lăn bánh khi gập, mô hình vi sai bánh, hỗ trợ lực đẩy                                       | ← `phi_ref`, `cmd_vel`, `joint_states`; → `fold_*_cmd`, `wheel_*_cmd`, `phi` | core active                                  |
| `scripts/atmo_urdf_demo.py`            | Phát `joint_states` mẫu (φ quét 0 ↔ 90°) cho RViz                                                                              | → `robot_state_publisher`                                                    | tooling (dev)                                |
| `hooks/atmo_robot.{dsv,sh}.in`         | Thêm `share/` và `share/atmo_robot/models` vào `GZ_SIM_RESOURCE_PATH`                                                          | ← ament_environment_hooks                                                    | config/param                                 |
| `CMakeLists.txt`, `package.xml`        | Build ament_cmake; cài `config launch models urdf`, cài program vào `lib/atmo_robot`                                           |                                                                              | core active (build)                          |
| `README.md`                            | Tóm tắt gói, quy ước                                                                                                           |                                                                              | doc                                          |




### 2.2 `src/atmo_control/` — điều khiển, nhiệm vụ, tooling


| Thành phần                                  | Trách nhiệm                                                                                                                                                                       | Upstream → downstream                                                    | Phân loại                   |
| ------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------ | --------------------------- |
| `atmo_control/registry.py`                  | `CONTROLLERS` = dict tên → lớp; `make_controller(name, model)`                                                                                                                    | ← 7 thư mục luật; → `mission_node`, `offline_sim`                        | core active                 |
| `atmo_control/common/model.py`              | `AtmoModel`: đọc SDF cơ khí (`atmo_base`) → `Config` (m, c, I_G, rotor, B_u) theo φ; `G`, `half_track`, `ground_height`                                                          | ← `atmo_base/model.sdf`; → mọi luật, `mission_node`, `offline_sim`      | core active                 |
| `atmo_control/common/flight.py`             | `CascadeController.update()`: vòng ngoài → a_des, đổi sang lực đẩy/tư thế, vòng trong → ω̇_d, mô-men, phân bổ; `State`, `Reference`, `FlightLimits`, `FlightOutput`, `Integrator` | ← luật con; → `mission_node`, `offline_sim`                              | core active (framework)     |
| `atmo_control/common/allocation.py`         | `allocate(cfg, thrust, tau)` → `AllocResult` (ưu tiên lực đẩy > roll/pitch > yaw); `u_to_pwm`                                                                                     | ← `model.Config`; → `flight.py`, `rc_override.py`                        | core active                 |
| `atmo_control/common/eso.py`                | `ESO2`: bộ quan sát trạng thái mở rộng bậc 2                                                                                                                                      | ← `adrc`, `fuzzy_adrc`, `rbf_adrc`                                       | core active                 |
| `atmo_control/common/rbf.py`                | `AdaptiveRBF`: mạng RBF thích nghi (5×5 tâm Gauss)                                                                                                                                | ← `rbf_adrc`, `rbf_smc`                                                  | core active                 |
| `atmo_control/common/fuzzy.py`              | `memberships`, `FuzzyGain`: suy luận mờ Sugeno bậc 0                                                                                                                              | ← `fuzzy_adrc`, `fuzzy_smc`                                              | core active                 |
| `atmo_control/common/ground_tracker.py`     | `GroundTracker`: Kanayama + tích phân + vòng trong gyro; `GroundGains`                                                                                                            | ← `mission_node` (bám đất)                                               | core active                 |
| `atmo_control/common/trajectory.py`         | `quintic`, `Quintic`, `Hold`, `Lemniscate`, `Sequence`, `SpeedProfile`                                                                                                            | ← `mission_node`, `offline_sim`, test                                    | core active                 |
| `atmo_control/common/geometry.py`           | `wrap_pi`, `sat`, `quat_to_rot`, `rot_to_euler`, `euler_to_rot`, `axis_angle`, `rpy_to_rot`                                                                                       | ← mọi nơi                                                                | core active                 |
| `atmo_control/common/rc_override.py`        | `motor_override`, `release_override`: dựng bản tin CH9..13                                                                                                                        | ← `mission_node`; → MAVROS                                               | core active (mới tách)      |
| `atmo_control/common/mission_log.py`        | `MissionLog`: ghi `log.csv` + `info.txt`, danh sách cột `COT`                                                                                                                     | ← `mission_node`; → `plot_log`                                           | core active (mới tách)      |
| `atmo_control/common/mission_node.py`       | `AtmoMission`: máy trạng thái `Ph`, ROS I/O, an toàn, log; `main()`                                                                                                               | ← registry, model, flight, tracker, trajectory, rc_override, mission_log | core active (trung tâm)     |
| `atmo_control/pid/controller.py`            | `PIDController`, `PIDGains`                                                                                                                                                       | ← flight                                                                 | core active                 |
| `atmo_control/smc/controller.py`            | `SMCController`, `SMCGains`; điểm móc `switch_gain_*`, `disturbance_*`                                                                                                            | ← flight                                                                 | core active                 |
| `atmo_control/adrc/controller.py`           | `ADRCController`, `ADRCGains`, `ESO2`                                                                                                                                             | ← flight, eso                                                            | core active                 |
| `atmo_control/rbf_adrc/controller.py`       | `RBFADRCController`, `RBFADRCGains` (kế thừa ADRC)                                                                                                                                | ← adrc, rbf                                                              | core active                 |
| `atmo_control/fuzzy_adrc/controller.py`     | `FuzzyADRCController` (kế thừa ADRC), bảng `KP_TABLE`, `KD_TABLE`                                                                                                                 | ← adrc, fuzzy                                                            | core active                 |
| `atmo_control/rbf_smc/controller.py`        | `RBFSMCController` (kế thừa SMC)                                                                                                                                                  | ← smc, rbf                                                               | core active                 |
| `atmo_control/fuzzy_smc/controller.py`      | `FuzzySMCController` (kế thừa SMC), `_Deriv`, `ETA_TABLE`                                                                                                                         | ← smc, fuzzy                                                             | core active                 |
| `atmo_control/tools/offline_sim.py`         | Mô phỏng thân cứng 6-DOF ngoài ROS, so sánh 7 bộ; `scenario`, `simulate`                                                                                                          | ← model, registry, trajectory, flight                                    | tooling                     |
| `atmo_control/tools/plot_log.py`            | Vẽ log, tính chỉ tiêu từng pha                                                                                                                                                    | ← `~/AtmoLogs/*/log.csv`                                                 | tooling                     |
| `atmo_control/tools/viz_node.py`            | `AtmoViz`: TF map→base_link, đường đi thực, marker pha/sai số, đóng tem thời gian joint_states                                                                                    | ← pose, `planned_path`, `reference`, `phi`; → RViz                       | tooling                     |
| `atmo_control/tools/kill_sim.py`            | Tắt tiến trình mô phỏng còn sót (SIGINT → SIGKILL)                                                                                                                                | → process table                                                          | tooling                     |
| `atmo_control/config/mission.yaml`          | Tham số node nhiệm vụ (kịch bản, motor, an toàn)                                                                                                                                  | → `atmo_mission`                                                         | config/param                |
| `atmo_control/launch/sim_mission.launch.py` | Chép Lua vào `./scripts/`, gọi `atmo_runway` + RViz, chạy `atmo_mission` sau 5 s                                                                                                  | → atmo_robot, rviz.launch, atmo_mission                                  | core active (orchestrator)  |
| `atmo_control/launch/rviz.launch.py`        | Throttle joint_states 30 Hz, robot_state_publisher, `atmo_viz`, rviz2                                                                                                             | → viz_node, rviz2                                                        | core active                 |
| `atmo_control/rviz/atmo_sim.rviz`           | Cấu hình RViz cho mô phỏng nhiệm vụ                                                                                                                                               | → rviz2                                                                  | config/param                |
| `atmo_control/lua/atmo_passthrough.lua`     | Chạy *trong ArduPilot*: CH9..12 → SERVO1..4 khi armed + GUIDED + CH13                                                                                                             | ← CH9..13; → servo output                                                | core active (firmware-side) |
| `atmo_control/test/test_atmo_control.py`    | 15 test: mô hình, phân bổ, quỹ đạo, mờ, bám đất, 7 bộ offline                                                                                                                     | ← toàn bộ common + registry                                              | core active (test)          |
| `setup.py`, `setup.cfg`, `package.xml`      | Đóng gói ament_python, entry point 5 executable                                                                                                                                   |                                                                          | core active (build)         |




### 2.3 Submodule (upstream/vendor)


| Thư mục                      | Nội dung dùng                                                                                                     | Phân loại                         |
| ---------------------------- | ----------------------------------------------------------------------------------------------------------------- | --------------------------------- |
| `src/ardupilot/`             | Firmware SITL ArduCopter; có `scripts/` chạy Lua                                                                  | vendor (fork)                     |
| `src/ardupilot_gazebo/`      | `ArduPilotPlugin`, model mẫu                                                                                      | vendor (fork)                     |
| `src/ardupilot_gz/`          | `ardupilot_gz_bringup` (launch `robots/robot.launch.py`), `ardupilot_gz_gazebo` (world `runway.sdf`), description | vendor (fork)                     |
| `src/ros_gz/`                | `ros_gz_bridge`, `ros_gz_sim`                                                                                     | vendor                            |
| `src/sdformat_urdf/`         | `sdformat_urdf` cho robot_state_publisher                                                                         | vendor                            |


---



## 3. Full Source-Code Flow (End-to-End)



### 3.1 Config / Generation flow (chạy tay, offline)

```mermaid
flowchart LR
  P["P dict, CUM, SIDE<br/>gen_atmo_model.py"] --> C["Tính phụ trợ<br/>Ro, Ri, I_w_*, m_plate, I_plate, area, cda, rp_g..."]
  C --> M0["model_base_sdf() → models/atmo_base/model.sdf"]
  C --> M1["model_sdf() → models/atmo/model.sdf (include atmo_base)"]
  C --> M2["with_ardupilot_sdf() → models/atmo_with_ardupilot/model.sdf (include atmo)"]
  C --> M3["write_stl() → meshes/rim.stl, ring_gear.stl, belt_*.stl"]
  M0 --> U["sdf_to_urdf() → urdf/atmo.urdf"]
```



Điểm neo: `main()` ghi đè trực tiếp các file trong `models/` và `urdf/`. `atmo_control/setup.py`
đóng gói `config/`, còn `atmo_robot/CMakeLists.txt` cài `config launch models urdf`.
**Không sửa tay file sinh ra** (`doc/atmo_robot.md`).

### 3.2 Control flow của node nhiệm vụ (`mission_node.py`)

Entry point: `main()` → `AtmoMission()` → timer 100 Hz → `step()` → `_step()`.

```
_step()
 ├─ set_streams()                       (mỗi 1 s: đặt stream rate cho ATTITUDE/LOCAL_POSITION...)
 ├─ pub_contact                         (/atmo/ground_contact: pha đất hoặc SPINUP chưa rời đất)
 ├─ pha WAIT → ph_wait() → return       (chờ MAVROS, pose, IMU, φ; ghi z_ground)
 ├─ stale()? → abort()                  (pose/IMU trễ > stale_timeout)
 ├─ FLY/SPINUP và nghiêng > tilt_abort? → abort()
 ├─ getattr(self, "ph_" + ph.lower())()  ← điều phối theo ten pha
 └─ log(); mỗi 5 bước publish_ref()      (20 Hz cho RViz)
```

Máy trạng thái `Ph` (control flow chính):

```mermaid
stateDiagram-v2
  [*] --> WAIT
  WAIT --> DRIVE1: sẵn sàng, drive1_length > 0
  WAIT --> UNFOLD: sẵn sàng, drive1_length = 0
  DRIVE1 --> UNFOLD: hết lịch tốc độ + 1 s
  UNFOLD --> ARM: φ tới takeoff_phi (0,5 s ổn định)
  ARM --> SPINUP: GUIDED + armed
  SPINUP --> FLY: airborne()
  FLY --> LAND: touched_down()
  LAND --> FOLD: lực đẩy giảm về 0
  FOLD --> DRIVE2: φ ≈ 90°, drive2_radius > 0
  FOLD --> DONE: φ ≈ 90°, drive2_radius = 0
  DRIVE2 --> DONE: hết vòng
  DONE --> [*]
  WAIT --> ABORT: lỗi
  DRIVE1 --> ABORT
  UNFOLD --> ABORT: quá 15 s
  ARM --> ABORT: quá 15 s
  SPINUP --> ABORT: quá spin_ramp + 3 s
  FLY --> ABORT: không chạm đất sau traj.T + 8 s
  ABORT --> [*]
```



Mỗi pha:


| Pha            | Hàm                  | Ra lệnh                                                                             |
| -------------- | -------------------- | ----------------------------------------------------------------------------------- |
| `WAIT`         | `ph_wait`            | giữ φ = 90°, chờ dữ liệu, ghi `z_ground = z − z_g(φ)`                               |
| `DRIVE1`       | `ph_drive1`          | `phi_cmd(90°)`, `drive_step()` → `cmd_vel`                                          |
| `UNFOLD`       | `ph_unfold`          | `phi_cmd(takeoff_phi)`, chờ `phi_settled`                                           |
| `ARM`          | `ph_arm`             | `send_rc(0)`, gọi service `set_mode GUIDED`, `arming True`                          |
| `SPINUP`       | `ph_spinup`          | `send_rc(đều = spin_factor·u_hover(φ)·ramp)`                                        |
| `FLY`          | `ph_fly`             | `ctrl.update(state, ref, dt)` → `send_rc(out.alloc.u)`; quỹ đạo từ `start_flight()` |
| `LAND`         | `ph_land`            | giảm đều `u_land` → 0, rồi `finish_motors`                                          |
| `FOLD`         | `ph_fold`            | `phi_cmd(90°)`, chờ ổn định, chuẩn bị vòng tròn                                     |
| `DRIVE2`       | `ph_drive2`          | `drive_step()` → `cmd_vel`                                                          |
| `DONE`/`ABORT` | `ph_done`/`ph_abort` | dừng bánh (ABORT đã xử lý trong `abort()`)                                          |


`abort(reason)`: đang `FLY` và armed → `release_rc()` + chuyển mode `LAND` (ArduPilot tự hạ);
đang trong `MOTOR_PHASES` → `finish_motors()`; ngược lại dừng bánh và chuyển `ABORT`.

### 3.3 Data flow (tín hiệu)

```
Gazebo ──joint_states (1 kHz)──> bridge ──> atmo_morph_drive ──phi (trung bình 2 tay)──> atmo_mission
Gazebo ──odometry/pose────────> bridge ──> MAVROS ──local_position/pose (ENU)──────────> on_pose()
Gazebo ──imu──────────────────> bridge ──> MAVROS ──imu/data (FLU)─────────────────────> on_imu()
MAVROS ──state (armed/mode/connected)────────────────────────────────────────────────> on_state()
atmo_mission ──phi_ref (Float64)──> atmo_morph_drive ──fold_left/right_cmd──> Gazebo servo
atmo_mission ──cmd_vel (Twist)────> atmo_morph_drive ──wheel_left/right_cmd──> Gazebo motor
atmo_mission ──rc/override (CH9..13)──> ArduPilot ──Lua──> SERVO1..4 ──> Gazebo rotor
atmo_mission ──planned_path, reference, mission_phase──> atmo_viz ──> RViz
atmo_mission ──ground_contact──> atmo_morph_drive (quyết định lắc bánh)
```

Trong bộ điều khiển bay, `CascadeController.update(x, r, dt)` là "xương sống" dữ liệu:

```
e_p = r.p − x.p,  e_v = r.v − x.v
a_des = position_law(...)            ← luật riêng (PID/SMC/ADRC/...)
a_des = clip(a_des, ±a_xy, ±a_z)     ← FlightLimits
f = a_des + g·e₃;  T = m·f·(R e₃)
Θ_d = (asin(...), atan2(...), ψ)     ← chặn ±tilt
e_Θ = Θ_d − Θ (wrap ψ)
ω̇_d = attitude_law(...)             ← luật riêng
τ = I_G(φ) ω̇_d + ω × I_G(φ) ω
alloc = allocate(cfg(φ), T, τ)       ← B_u(φ)·u = [T; τ]
applied(a_des, ω̇_d, alloc, dt)       ← cập nhật ESO/RBF bằng lệnh đã chặn
```



### 3.4 Data flow của chạy đất

```
SpeedProfile(t) → (v_r, ω_r)
Kanayama: ref tích phân từ (v_r, ω_r) → (X_r, Y_r, ψ_r)
  e_x, e_y = R(−ψ)[X_r − X, Y_r − Y], e_ψ = ψ_r − ψ
  v_cmd, ω_cmd = ... + k_iy ∫e_y
  ω_out = ω_cmd + k_r(ω_cmd − r_gyro) + k_ir ∫(ω_cmd − r_gyro)
Twist(v_cmd, ω_out) → atmo_morph_drive
  l_b(φ) = a + (b + R_w)cos φ
  ω_L,R = (v ∓ ω·χ·l_b)/R_w, chặn bởi wheel_speed_max
```



### 3.5 Luồng biến hình (`atmo_morph_drive`)

```
phi_ref ─> on_phi_ref ─> FoldTrajectory (bậc 5, T = max(T_min, 1,875·|Δφ|/φ̇_max))
                     └─(ground_fold_assist=thrust, đứng đất)─> ThrustAssist:
                          idle → arming → spool → spinup → fold → spindown → idle
timer 50 Hz ─> step():
  ├─ thrust_step() nếu assist đang chạy → send_attitude(u) (AttitudeTarget qua MAVROS)
  ├─ publish fold_left/right_cmd = φ(t)
  ├─ publish phi = φ đo (từ joint_states)
  ├─ nếu đang gập & đứng đất & assist=roll → lắc bánh tới–lui, return
  └─ drive(φ): cmd_vel → (ω_L, ω_R) → wheel_left/right_cmd
```

---



## 4. Step-by-Step Deep Dive (Anatomy of the Workspace)

Đi từ nền móng thấp nhất lên tầng cao nhất, theo góc nhìn hiểu code.

### Tầng 0 — Thông số vật lý (`atmo_robot/tools/gen_atmo_model.py`)

- **Điểm neo:** dict `P` (dòng ~34) và `CUM = {1: (+1,−1,+1), ...}` (f trước/sau, s trái/phải, σ chiều quay).
- **Hệ quy chiếu:** x trước, y trái, z lên, gốc O ở tâm thân, ngang trục khớp. Tay `s` quay `R_x(−s·φ)` quanh khớp ở `y = s·a`.
- **Giả định thiết kế:** mọi khâu chỉ tịnh tiến so với khâu cha ở φ = 0; khớp gập khai báo trục `(−s, 0, 0)` để vị trí khớp = φ cho cả hai tay.
- **Khớp nối dễ nhầm:**
  - `m_arm` bao gồm cả 2 vành bánh; `I_plate` được tách ngược ra bằng `I_arm − 2·I_w` (`assert min(I_plate) > 0`).
  - `area` và `cda` của LiftDrag không phải thông số tự do: chúng được suy ra từ `kT`, `kM`, `omega_sim`, `r_cp` để mô hình khí động khớp hằng số lực đẩy/mô-men mong muốn.
  - Bánh dùng 36 quả cầu thay vì hình trụ vì lý do pháp tuyến va chạm (xem `GHI_CHU_MO_HINH_GAZEBO.md` §6).



### Tầng 1 — Mô tả cơ khí (`atmo_robot/models/`, `urdf/`)

- `atmo_base/model.sdf`: `base_link` (thân + cảm biến + gắn servo/bracket), `arm_left/right` (tấm tay + vành răng + đai), `wheel_1..4`, `rotor_1..4`, các `fold_*_joint`, `wheel_*_joint`, `rotor_*_joint`.
- `atmo/model.sdf`: `include merge` của `atmo_base`, thêm `JointPositionController` (servo gập) và `JointController` (motor bánh).
- `atmo_with_ardupilot/model.sdf`: `include merge` của `atmo`, thêm `JointStatePublisher`, `OdometryPublisher`, LiftDrag ×8 (2 lá × 4 cánh) và `ArduPilotPlugin` với 4 `<control channel>`.
- `urdf/atmo.urdf`: 15 khâu (`base_link`, `base_inertia` mang quán tính thân vì KDL không nhận quán tính khâu gốc, 2 tay, 4 bánh, 4 cánh, `imu_link`, `gps_link`, `fcu_link`), 14 khớp; `wheel_3` mimic `wheel_2`, `wheel_4` mimic `wheel_1` (xác nhận: dòng 346 và 360 của URDF).
- **Khớp nối dễ nhầm:** URDF là *artifact* sinh ra chỉ để phục vụ TF/RViz/MATLAB; `AtmoModel` của bộ điều khiển đọc thẳng SDF `atmo_base`, nên URDF không còn là input runtime.



### Tầng 2 — Firmware / SITL

- ArduCopter chạy ở vai trò cảm biến + EKF + an toàn. Tham số khung Quad-X trong `gazebo-atmo.parm`.
- `ArduPilotPlugin` (trong `atmo_with_ardupilot/model.sdf`) nhận lệnh servo từ SITL và quay `rotor_i_joint`; LiftDrag tạo lực đẩy.
- Lua `atmo_passthrough.lua`: hàm `update()` chạy mỗi 5 ms; chỉ ghi đè khi `armed and mode == GUIDED and CH13 ≥ 1800` và cả 4 kênh PWM hợp lệ trong [1000, 2000]; dùng `SRV_Channels:set_output_pwm_chan_timeout(i, pwm, 50)`.
- **Khớp nối dễ nhầm:** `SWITCH_ON` trong Lua là 1800, còn node gửi `SW_ON = 2000`; điều kiện là "≥ ngưỡng", không phải bằng. Hai ngưỡng chỉ cần nhất quán theo bất đẳng thức.
- IMU phải xoay 180° quanh x trong SDF, và `gazeboXYZToNED` là `0 0 0 180 0 90`; sai chi tiết này robot lật ngay khi cất cánh.



### Tầng 3 — Middleware / bridge

- `ros_gz_bridge` đọc `atmo_bridge.yaml` (có placeholder `{{ world_name }}`, `{{ robot_name }}` do `robot.launch.py` thay bằng file tạm).
- MAVROS kết nối tới SITL; các topic chuẩn dùng: `/mavros/state`, `local_position/pose`, `local_position/velocity_local`, `imu/data`, `rc/override`, `cmd/arming`, `set_mode`, `cmd/command`, `set_message_interval`, `setpoint_raw/attitude`.
- **Khớp nối dễ nhầm:** có *hai* đường dữ liệu song song từ Gazebo: qua bridge ROS (`joint_states`, `odometry`) và qua MAVLink→MAVROS (`local_position`, `imu`). Vị trí/IMU cho bộ điều khiển bay lấy từ MAVROS (đã qua EKF), còn góc gập φ lấy từ `joint_states` qua `atmo_morph_drive` vì tần số 1 kHz quá tải Python nếu đọc thẳng.



### Tầng 4 — Framework điều khiển (`atmo_control/common/`)

Thứ tự phụ thuộc: `geometry` ← `model` ← `allocation` ← `flight` ← luật cụ thể.

- `model.py`: `AtmoModel._pose(link, q)` là đệ quy động học thuận trên cây khớp; `config(φ)` cache theo `round(φ, 4)` (tối đa `CACHE_MAX`).
- `flight.py`: điểm móc (hook) `position_law`, `attitude_law`, `applied`; `Integrator` chặn tích phân theo trục bị bão hòa (`freeze`).
- `allocation.py`: phân rã `[T; τ]` thành `u_T`, `u_rp`, `u_y`, giữ lực đẩy rồi roll/pitch, cắt yaw trước; cờ bão hòa dùng dừng tích phân/ESO chu kỳ sau.
- `ground_tracker.py`: `ref` tích phân từ lịch tốc độ; vòng trong gyro tùy chọn khi `r_meas` khác `None`.



### Tầng 5 — Luật điều khiển (7 thư mục)

Mỗi luật chỉ override điểm móc; kế thừa dùng chung:


| Luật       | Kế thừa             | Override                                    |
| ---------- | ------------------- | ------------------------------------------- |
| PID        | `CascadeController` | `position_law`, `attitude_law`, `reset`     |
| SMC        | `CascadeController` | + điểm móc `switch_gain_*`, `disturbance_*` |
| ADRC       | `CascadeController` | + `gains_*`, `extra_comp_*`, `applied`      |
| RBF-ADRC   | `ADRCController`    | `extra_comp_*`                              |
| Fuzzy-ADRC | `ADRCController`    | `gains_*`                                   |
| RBF-SMC    | `SMCController`     | `disturbance_*`                             |
| Fuzzy-SMC  | `SMCController`     | `switch_gain_*`                             |


`registry.py` là bảng tra duy nhất; thêm luật = thêm thư mục + một dòng trong `CONTROLLERS`.

### Tầng 6 — Node nhiệm vụ (`mission_node.py`)

- **Điểm neo:** `AtmoMission._step()` là trung tâm; `Ph` là enum chuỗi; tên hàm pha suy ra bằng `"ph_" + ph.lower()`.
- **Giả định thiết kế:**
  - Cất cánh/đáp dùng lực đẩy đều vòng hở vì khi còn chạm đất, lực bánh làm bộ điều khiển bay hiểu sai.
  - φ đo được (từ servo/joint_states) đại diện cho hình học thật để tính `B_u(φ)`.
  - Log ghi mỗi chu kỳ khi không ở DONE/ABORT.
- **Khớp nối dễ nhầm:**
  - `z_ground` là mốc mặt đất suy ra từ pose lúc WAIT, không phải hằng số cấu hình.
  - Trong `ph_fly`, `t_descent` là tổng thời gian các đoạn trước khi hạ, tính lúc `start_flight()`.
  - `abort()` khi FLY **không** tắt motor mà trả quyền cho ArduPilot (mode LAND).



### Tầng 7 — Node biến hình (`atmo_morph_drive.py`)

- `FoldTrajectory`: quỹ đạo gập thuần toán (không phụ thuộc ROS), `folding()` phản ánh cả độ trễ cơ khí.
- `ThrustAssist`: máy trạng thái lực đẩy đỡ, không phụ thuộc ROS (nhận `fcu_state`, callback `arm`, `fold_done`, `on_start_fold`).
- `MorphDrive`: node ROS nối tất cả, đọc `ground_contact` để quyết định lắc bánh.
- **Khớp nối dễ nhầm:** `phi` phát ra là φ đo được (từ joint_states) chứ không phải φ lệnh; `min_drive_phi` chặn bánh khi chưa chạm đất đúng tư thế; `track_scale` χ chỉ áp cho thành phần quay, không áp cho tốc độ thẳng.



### Tầng 8 — Tooling

- `offline_sim.py`: dùng chính `AtmoModel` + registry + `CascadeController`; tích phân 1 kHz, điều khiển 10 ms; nhiễu = khối lượng +10 %, lực đẩy −5 %, gió, trễ motor 30 ms, nhiễu đo. **Đây là vòng kiểm thử nhanh nhất của luật điều khiển.**
- `plot_log.py`: đọc `log.csv` theo header (không theo thứ tự cột cứng), tính RMS/max từng pha, vẽ hình.
- `viz_node.py`: phát TF `map → base_link` từ pose, đóng lại tem thời gian `joint_states` (Gazebo dùng giờ mô phỏng, pose dùng giờ thực) để RViz ghép được chuỗi TF.
- `kill_sim.py`: danh sách `PATTERNS` tiến trình, gửi SIGINT, chờ 3 s, còn thì SIGKILL.

---



## 5. Cross-Cutting Concerns & Debt Map



### 5.1 Quy ước chung


| Mục           | Quy ước                                                                                                                                |
| ------------- | -------------------------------------------------------------------------------------------------------------------------------------- |
| Hệ trục       | ENU (ROS world), FLU (body, MAVROS), Gazebo z-lên; ArduPilot x-trước y-phải z-xuống (chuyển trong plugin/SDF)                          |
| Đơn vị        | SI (m, rad, kg, s, N, N·m); PWM là µs; cờ chuẩn hóa u ∈ [0, 1] = Ω²/Ω_max²                                                             |
| Góc gập       | φ = 0 bay, φ = π/2 chạy; khớp `fold_*_joint` có vị trí bằng φ                                                                          |
| Cụm cánh      | i = 1..4 = Quad-X ArduPilot = SERVO1..4; σ = +1 CCW                                                                                    |
| Đặt tên       | Python snake_case; lớp `*Controller`, `*Gains`, `*Config`; file theo chức năng; docstring tiếng Việt                                   |
| Tham số       | Khai báo qua `self.declare_parameter`; mặc định nằm trong code (dataclass hoặc `p("name", default)`), file `mission.yaml` chỉ override |
| Nguồn chân lý | `P` (gen) cho hình học; URDF cho bộ điều khiển; `gazebo-atmo.parm` cho ArduPilot                                                       |




### 5.2 Bất đồng bộ giữa docs và code (đã kiểm tra)


| Nơi                                   | Docs nói                          | Code/workspace thực tế                                                                  | Ghi chú                                           |
| ------------------------------------- | --------------------------------- | --------------------------------------------------------------------------------------- | ------------------------------------------------- |
| `doc/atmo_control.md` mục Test        | "14 test"                         | 15 test (hiện đã sửa trong doc)                                                         | đã cập nhật                                       |
| `doc/atmo_control.md` – MPC           | "MPC chưa chuyển sang"            | Không có module MPC trong `registry.py`                                                 | nhất quán                                         |
| `doc/atmo_robot.md` – khâu URDF       | 15 khâu                           | `atmo.urdf` có đúng 15 link (xác nhận bằng grep)                                        | nhất quán                                         |
| `doc/atmo_robot.md` – bảng hỗ trợ gập | "lực đẩy kẹt ở ~61°"              | Code `ThrustAssist` có đủ các mode; kết quả đo là từ thực nghiệm, không tái lập offline | cần thử trên mẫu thật                             |
| `doc/atmo_control.md` – bảng SITL     | Lệch ngang vòng tròn 36,6–46,0 mm | Đó là cột "trước khi có vòng trong"; dòng dưới ghi 10,5–11,1 mm                         | dễ đọc nhầm, hai bộ số khác nhau nằm cùng bảng    |
| `README.md`                           | Cấu trúc `src/atmo_control`       | Đúng, nhưng chưa nêu `rc_override.py`, `mission_log.py` mới tách                        | cập nhật khi cần                                  |
| `atmo_control/package.xml`            | `exec_depend`                     | Không khai báo `ros_gz*`/`mavros` trực tiếp (chỉ `mavros_msgs`)                         | phụ thuộc ràng buộc lỏng                          |




### 5.3 Vùng rủi ro / nợ kỹ thuật

1. **URDF vừa là artifact vừa là input runtime.** Sinh lại URDF làm thay đổi mô hình điều khiển mà không có test nào bắt được sự khác biệt ngoài `test_mass_and_hover` và `test_rotor_geometry_matches_report`.
2. `Config` **cache theo** `round(φ, 4)`**.** Cache là nội suy bậc 0 theo ô; φ nhảy > 1e-4 rad sẽ tính lại (đắt hơn nhưng đúng). `CACHE_MAX` giới hạn bộ nhớ.
3. `mission_node.py` **vẫn là file lớn nhất (~587 dòng).** Máy trạng thái, ROS I/O, an toàn, quỹ đạo vẫn chung một lớp. Các hướng tách tiếp: `mission_phases` (mỗi pha một lớp) hoặc `mission_io` (ROS interface).
4. `atmo_robot/scripts/__pycache__/*.pyc` **từng bị track.** Đã bỏ khỏi index và thêm `__pycache__/` vào `.gitignore` trong refactor này.
5. **Phụ thuộc 2 chuỗi module** `ros_gz` **⇄** `ardupilot_gz` **⇄** `sdformat_urdf` **theo đúng bản fork.** Bản upstream khác bản fork có thể làm `robot.launch.py` hoặc bridge sai (`doc/ROS2_Gazebo_ArduPilot_Setup.md` mô tả cài đặt).
6. **Hai ngưỡng CH13 (1800 trong Lua, 2000 trong node).** Đúng theo bất đẳng thức nhưng dễ gây hiểu nhầm khi sửa.
7. `atmo_morph_drive.py` **gộp nhiều trách nhiệm vào một file ~417 dòng.** Đã tách `FoldTrajectory` và `ThrustAssist`; `MorphDrive` vẫn giữ ROS I/O + bánh + quyết định lắc bánh.
8. **Hai gói mô tả robot có license khác nhau** (`atmo_robot` GPL-3.0, `atmo_control` BSD-3-Clause); `atmo_robot` kéo theo GPL từ upstream.
9. `SpeedProfile.__init__` **có nhánh** `a_max·t_a² > L`**.** Khi quãng đường quá ngắn, `v_max` bị ghi đè cục bộ; `t_c` có thể bằng 0. Đây là edge case đáng test thêm.
10. `plot_log.load()` **dựa vào header.** Đã thêm kiểm tra cột bắt buộc; log cũ thiếu cột sẽ báo lỗi rõ ràng thay vì KeyError mơ hồ.
11. `mission_node.py` **tin tưởng** `self.phi` **khác** `None` **trong pha sau WAIT.** WAIT đảm bảo điều này, nhưng các pha sau không kiểm tra lại; nếu tín hiệu `phi` mất đột ngột giữa chừng, `ground_height(self.phi)` sẽ ném TypeError trước khi `stale()` (chỉ kiểm pose/IMU) bắt được.



### 5.4 File/nhánh đáng chú ý khi refactor


| File                                   | Lý do                                                       |
| -------------------------------------- | ----------------------------------------------------------- |
| `mission_node.py`                      | Trung tâm; pha, an toàn, log, ROS I/O đan xen               |
| `atmo_morph_drive.py`                  | Máy trạng thái lực đẩy + quỹ đạo gập + bánh xe              |
| `gen_atmo_model.py`                    | Sinh artifact; mọi thay đổi `P` đều lan ra URDF/SDF/STL     |
| `flight.py` + `allocation.py`          | Xương sống số học của mọi luật; sửa ở đây ảnh hưởng cả 7 bộ |
| `models/*/model.sdf`, `urdf/atmo.urdf` | Artifact, không sửa tay                                     |
| `registry.py`                          | Điểm mở rộng duy nhất để thêm luật                          |


---



## 6. Ghi chú về đầu vào yêu cầu

Yêu cầu không kèm tài liệu HLD nào trong workspace (không có file `HLD_*.md` trong repo).
Tài liệu này được viết độc lập từ source code, `doc/` và cấu trúc repo thực tế.