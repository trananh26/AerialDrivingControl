# atmo_control: bộ điều khiển cho robot bay–chạy biến hình

Gói `src/atmo_control` hiện thực chương 4 của báo cáo *Mô hình hóa robot bay–chạy*
trên ROS 2 + ArduPilot, chạy được cả trong mô phỏng (Gazebo + SITL) lẫn trên robot thật:

- **7 bộ điều khiển bay** cùng một khung tầng vị trí – tư thế và cùng khâu phân bổ lực
  đẩy theo góc gập φ: PID, SMC, ADRC, RBF-ADRC, fuzzy-ADRC, fuzzy-SMC, RBF-SMC.
- **Máy trạng thái** chạy đất → cất cánh → bay → đáp → chạy đất (bảng 4.6 của báo cáo).
- **Bộ bám quỹ đạo mặt đất** Kanayama + tích phân, có hệ số giãn vết χ (mục 4.1.12).

MPC của báo cáo (MATLAB) chưa được chuyển sang: cần bộ giải QP (osqp) chưa có trên máy.

---

## 1. Chạy

Hướng dẫn từng bước (mở mấy terminal, gõ gì ở đâu, thấy gì là đúng, lỗi hay gặp):
[HUONG_DAN_CHAY.md](HUONG_DAN_CHAY.md). Phần dưới đây là tóm tắt.

### Trọn nhiệm vụ trên Gazebo + SITL

```bash
cd ~/AerialDrivingControl          # SITL đọc Lua và eeprom.bin từ thư mục đang đứng
source install/setup.bash
ros2 launch atmo_control sim_mission.launch.py controller:=pid           # có giao diện Gazebo
ros2 launch atmo_control sim_mission.launch.py controller:=rbf_smc gui:=false
```

`controller` là một trong `pid`, `smc`, `adrc`, `rbf_adrc`, `fuzzy_adrc`, `fuzzy_smc`, `rbf_smc`.

Launch tự chép `lua/atmo_passthrough.lua` vào `./scripts/`, mở Gazebo + robot + SITL +
MAVROS + `atmo_morph_drive`, mở RViz (`rviz:=false` để tắt), rồi sau 5 s chạy node `atmo_mission`. Node tự chờ EKF, tự
chạy hết kịch bản và tự dừng; log lưu ở `~/AtmoLogs/<bộ điều khiển>_<thời gian>/`.

Kịch bản mặc định (`config/mission.yaml`, thu nhỏ từ bảng 4.9 cho vừa đường băng Gazebo):

| Pha | Mặc định |
|---|---|
| Chạy đất 1 | thẳng 2 m, 0,5 m/s, φ = 90° |
| Cất cánh | mở tay 90° → 45° trên đất, arm, tăng lực đẩy đều tới 1,15·u_hover(45°) trong 1,5 s |
| Bay | leo lên 2 m trong 6 s và mở φ → 0; hình số 8 Gerono A = B = 1,5 m trong 20 s |
| Hạ | đa thức bậc 5 trong 10 s tới điểm ảo dưới mức chạm 0,15 m, gập φ → 50° |
| Đáp | chạm đất → lực đẩy đều giảm về 0 trong 1,5 s → disarm → gập φ → 90° |
| Chạy đất 2 | một vòng tròn R = 1 m, rẽ trái, 0,5 m/s |

Đổi kịch bản: chép `config/mission.yaml`, sửa, rồi `params:=<file>`. Ví dụ chỉ treo thay
vì bay hình số 8: `flight_path: hover`; bỏ chạy đất: `drive1_length: 0`, `drive2_radius: 0`.

### Xem kết quả

```bash
ros2 run atmo_control plot_log                    # lần chạy mới nhất: chỉ tiêu + mission.png
ros2 run atmo_control plot_log --list
ros2 run atmo_control plot_log --compare ~/AtmoLogs/pid_… ~/AtmoLogs/smc_…   # compare.png
```

### So sánh nhanh không cần Gazebo

```bash
ros2 run atmo_control offline_sim               # 7 bộ, có nhiễu (khối lượng +10 %, lực đẩy −5 %, gió)
ros2 run atmo_control offline_sim --ideal -c pid smc --plot
```

Mô phỏng thân cứng 6 bậc tự do dùng chính mô hình URDF (có lực ngang do cánh nghiêng,
trễ motor 30 ms, nhiễu đo, điều khiển 100 Hz trễ một chu kỳ). Hữu ích để chỉnh hệ số
trước khi lên SITL.

### Test

```bash
cd src/atmo_control && python3 -m pytest test     # 15 test: mô hình, phân bổ, quỹ đạo, bám đất, 7 bộ
```

---

## 2. Cấu trúc gói

```
src/atmo_control/
├── atmo_control/
│   ├── common/                 phần dùng chung
│   │   ├── model.py            mô hình theo φ đọc từ URDF: m, c(φ), I_G(φ), cánh, B_u(φ)
│   │   ├── allocation.py       [T_Σ; τ] → u (ưu tiên lực đẩy > roll/pitch > yaw), u → PWM
│   │   ├── flight.py           khung tầng vị trí – tư thế, lớp cơ sở CascadeController
│   │   ├── eso.py              bộ quan sát trạng thái mở rộng (họ ADRC)
│   │   ├── rbf.py              mạng RBF thích nghi (RBF-ADRC, RBF-SMC)
│   │   ├── fuzzy.py            suy luận mờ Sugeno chỉnh độ lợi (fuzzy-ADRC, fuzzy-SMC)
│   │   ├── ground_tracker.py   Kanayama + tích phân
│   │   ├── trajectory.py       đa thức bậc 5, hình số 8, lịch tốc độ chạy đất
│   │   ├── geometry.py         quaternion, góc Euler
│   │   ├── rc_override.py      bản tin RC override CH9..13 (bật/tắt quyền motor cho Lua)
│   │   ├── mission_log.py      ghi log.csv + info.txt của một lần chạy
│   │   └── mission_node.py     node ROS: máy trạng thái, MAVROS, log
│   ├── pid/  smc/  adrc/  rbf_adrc/  fuzzy_adrc/  fuzzy_smc/  rbf_smc/
│   │                           mỗi thư mục một controller.py: chỉ luật điều khiển
│   ├── registry.py             tên → lớp bộ điều khiển
│   └── tools/                  offline_sim.py, plot_log.py, viz_node.py (RViz), kill_sim.py
├── config/mission.yaml         tham số node (kịch bản, motor, an toàn)
├── launch/                    sim_mission.launch.py, rviz.launch.py
├── rviz/atmo_sim.rviz
├── lua/atmo_passthrough.lua    chạy trong ArduPilot: RC override CH9..12 → SERVO1..4
└── test/
```

**Thêm một bộ điều khiển mới:** tạo thư mục `atmo_control/<ten>/controller.py` với lớp kế
thừa `CascadeController` (hoặc `SMCController` / `ADRCController` để dùng lại điểm móc),
đặt `NAME = "<ten>"`, cài `position_law()`, `attitude_law()` (và `applied()` nếu có bộ
quan sát), rồi thêm lớp vào `registry.py`. Mọi thứ khác dùng chung.

---

## 3. Đường đi của lệnh

```
                 ┌──────────────── atmo_mission (ROS, 100 Hz) ────────────────┐
/mavros/local_position (ENU) ─┐  │ máy trạng thái ─ bộ điều khiển bay ─ phân bổ B_u(φ) ─ u → PWM │──> /mavros/rc/override
/mavros/imu/data (FLU)  ──────┼─>│        └──── bộ bám mặt đất (Kanayama) ──> cmd_vel          │      CH9..12 = PWM, CH13 = 2000
/atmo/phi ────────────────────┘  │        └──── φ_ref ──────────────────────> phi_ref          │
                                 └────────────────────────────────────────────────────────────┘
ArduPilot: atmo_passthrough.lua ghi CH9..12 ra SERVO1..4 khi armed + GUIDED + CH13 > 1800
atmo_morph_drive: phi_ref → servo gập (đa thức bậc 5), cmd_vel → tốc độ bánh (v ∓ ω·χ·l_b)/R_w
```

ArduPilot chỉ còn làm EKF, đọc cảm biến và lưới an toàn: chuyển sang mode khác GUIDED,
hoặc ROS ngừng gửi quá 0,5 s, là script thôi ghi đè và ArduPilot lấy lại quyền.
Tham số cần cho đường này (đã có trong `atmo_robot/config/gazebo-atmo.parm`):
`SCR_ENABLE 1`, `RC_OVERRIDE_TIME 0.5`, `MAV_GCS_SYSID 1`, `DISARM_DELAY 0`.

Tại sao `DISARM_DELAY 0`: ROS cầm quyền motor từ lúc còn trên đất nên bộ phát hiện hạ cánh
của ArduPilot luôn báo "đang ở đất" và sẽ tự disarm sau 10 s, kể cả khi robot đang bay.
Vì cùng lý do đó, node báo trạng thái chạm đất cho `atmo_morph_drive` qua topic
`/atmo/ground_contact` (để chỉ lắc bánh gỡ kẹt khi thật sự đứng trên đất).

---

## 4. Máy trạng thái

| Pha | Vào khi | Lệnh cánh | φ, bánh |
|---|---|---|---|
| `WAIT` | khởi động | — | giữ 90°; chờ MAVROS, pose, IMU, φ; ghi mức mặt đất z₀ = z − z_g(φ) |
| `DRIVE1` | sẵn sàng | — | 90°; bám đường thẳng bằng Kanayama |
| `UNFOLD` | hết lịch chạy | — | mở tay 90° → 45° (node gập lắc bánh gỡ ma sát) |
| `ARM` | φ tới đích | u = 0 (CH13 bật sẵn) | GUIDED, arm |
| `SPINUP` | đã arm | 4 cánh cùng u, tăng tới 1,15·u_hover(φ) | — |
| `FLY` | z − z₀ > z_g(φ) + 3 cm | bộ điều khiển bay | φ → 0 khi leo, φ → 50° khi bắt đầu hạ |
| `LAND` | đang hạ, z − z₀ < z_g(φ) + 4 cm và v_z > −5 cm/s trong 0,15 s | 4 cánh cùng ū, giảm về 0 trong 1,5 s | — |
| `FOLD` | lực đẩy về 0 | trả quyền, disarm | gập 50° → 90° |
| `DRIVE2` | φ tới 90° | — | bám vòng tròn |
| `DONE` / `ABORT` | xong / lỗi | — | dừng bánh, lưu log |

Cất cánh và đáp dùng lực đẩy đều vòng hở (giống báo cáo) vì khi còn chạm đất, lực bánh
làm bộ điều khiển bay hiểu sai và đẩy lệch lực giữa các cánh.

ABORT khi: mất pose/IMU quá `stale_timeout` (1 s trong SITL, Gazebo đôi khi đứng hình
vài trăm ms), nghiêng quá 60°, không rời đất sau 3 s, không phát hiện chạm đất. Đang bay
thì trả quyền cho ArduPilot và chuyển `LAND`; đang trên đất thì tắt motor, disarm.
Ctrl+C node giữa chừng cũng xử lý như ABORT.

---

## 5. Khung điều khiển bay chung (báo cáo 4.4.1)

```
vòng ngoài (luật riêng)  e_p = p_r − p, e_v = v_r − v      → a_des (chặn ±4 ngang, ±6 đứng m/s²)
lực đẩy và tư thế         f = a_des + g e₃,  T_Σ = m f·(R e₃)
                          ϕ_d = asin((f_x sinψ − f_y cosψ)/|f|),  θ_d = atan2(f_x cosψ + f_y sinψ, f_z)  (chặn ±0,44 rad)
vòng trong (luật riêng)  e_Θ = Θ_d − Θ, ω                  → ω̇_d
mô-men                    τ_d = I_G(φ) ω̇_d + ω × I_G(φ) ω
phân bổ theo φ            B_u(φ) u = [T_Σ; τ_d],  u ∈ [0, 1]
```

`B_u(φ)`, `I_G(φ)`, tâm khối, vị trí và trục lực đẩy từng cánh tính từ SDF cơ khí
(`atmo_robot/models/atmo_base/model.sdf`) ở mỗi φ đo được, nên một luật dùng được cho mọi góc gập.
URDF (`atmo_robot/urdf/atmo.urdf`) chỉ còn cho TF/RViz/MATLAB.
Cột i của B_u là [F_z; τ] do cánh i tạo ra khi u_i = 1: F_i = k_T n_i,
τ_i = (r_i − c) × F_i − σ_i k_M k_T n_i (σ = +1 cánh quay CCW). Kiểm tra: u_hover(0) = 0,381,
u_hover(45°) = 0,539 (báo cáo: 0,54); ở φ = 90° B_u suy biến (cánh nằm ngang).

Khi không đủ lực: giữ lực đẩy tổng, rồi roll/pitch, cắt yaw trước. Cờ bão hòa dừng tích
phân / bộ quan sát ở chu kỳ sau. u → PWM: PWM = 1100 + 800·√(u / kT_scale)
(ESC/plugin: tốc độ cánh tuyến tính theo PWM, lực đẩy ∝ tốc độ²).

---

## 6. Bảy luật điều khiển

Ký hiệu như báo cáo; mỗi trục độc lập; hệ số mặc định nằm trong dataclass ở đầu mỗi
`controller.py`.

### PID (`pid/`, báo cáo 4.4.2)

```
a_des = a_r + K_p e_p + K_d e_v + K_i ∫e_p,      K_d = 3ω_n, K_p = 3ω_n², K_i = ω_n³
ω̇_d   = ω_a² e_Θ − 2ζω_a ω + 0,2 ω_a² ∫e_Θ
```
ω_n = (1,5; 1,5; 2) rad/s, ω_a = (8; 8; 4) rad/s, ζ = 0,9. Tích phân chặn ±0,5 m·s và ±0,2 rad·s.

### SMC (`smc/`, báo cáo 4.4.3)

```
s   = e_v + Λ e_p,      a_des = a_r + Λ e_v + k s + η sat(s/Φ)
s_a = −ω + Λ_a e_Θ,     ω̇_d   = −Λ_a ω + k_a s_a + η_a sat(s_a/Φ_a)
```
Λ = (1,5; 1,5; 2), k = (2; 2; 3), η = (0,5; 0,5; 0,8) m/s², Φ = 0,1 m/s;
Λ_a = (6; 6; 3), k_a = (8; 8; 4), η_a = (3; 3; 1) rad/s², Φ_a = 0,05 rad/s.
SMC gốc không có tích phân hay ước lượng nhiễu nên còn sai số tĩnh khi khối lượng/lực đẩy
lệch hoặc có gió đều (xem mục 8).

### ADRC (`adrc/`)

Mỗi trục coi là ẏ = u + f (y = vận tốc ở vòng ngoài, tốc độ góc ở vòng trong), f là nhiễu tổng.
ESO bậc 2 ước lượng f từ y đo được và lệnh đã áp dụng (sau khi chặn):
```
ż₁ = z₂ + u + 2ω_o (y − z₁),   ż₂ = ω_o² (y − z₁),   f̂ = z₂
a_des = a_r + ω_c² e_p + 2ω_c e_v − f̂
ω̇_d   = ω_a² e_Θ − 2ζω_a ω − f̂_a
```
ω_c = (1,5; 1,5; 2), ω_o = (6; 6; 8); ω_a = (8; 8; 4), ω_o,a = (25; 25; 15) rad/s.
f̂ thay khâu tích phân: bù sai lệch khối lượng, lực đẩy, quán tính, gió, lực ngang do cánh
nghiêng khi φ ≠ 0. ESO dừng cập nhật trục đang bị bão hòa.

### RBF-ADRC (`rbf_adrc/`)

ADRC + mạng RBF thích nghi học phần nhiễu ESO còn sót (nhiễu nhanh hơn ω_o, sai lệch phụ
thuộc trạng thái):
```
a_des = (luật ADRC) − Ŵᵀh(e_p, e_v),     s = e_v + λ e_p,     Ŵ̇ = −Γ h s − σΓŴ
```
Lưới 5×5 hàm Gauss trên (e/e_n, ė/ė_n). Γ = 0,2 (vị trí), 5 (tư thế), hệ số quên σ = 0,5:
phần nhiễu chậm đã có ESO gánh, Γ lớn hoặc σ nhỏ làm RBF và ESO cùng ước lượng một nhiễu
và chọi nhau (offline lý tưởng: RMS 25 mm với Γ 0,5 σ 0,01; 7 mm với Γ 0,2 σ 0,5).

### Fuzzy-ADRC (`fuzzy_adrc/`)

ADRC có k_p, k_d nhân với hệ số từ luật mờ Sugeno theo |e| và |ė| (3 tập Nhỏ/Vừa/Lớn):

| k_p × | ė Nhỏ | ė Vừa | ė Lớn |
|---|---|---|---|
| e Nhỏ | 1,0 | 0,9 | 0,8 |
| e Vừa | 1,2 | 1,1 | 1,0 |
| e Lớn | 1,5 | 1,4 | 1,2 |

| k_d × | ė Nhỏ | ė Vừa | ė Lớn |
|---|---|---|---|
| e Nhỏ | 1,0 | 1,15 | 1,3 |
| e Vừa | 0,9 | 1,0 | 1,15 |
| e Lớn | 0,8 | 0,9 | 1,0 |

Sai số lớn → tăng k_p kéo về nhanh; đang lao nhanh mà sai số nhỏ → tăng k_d để hãm.

### Fuzzy-SMC (`fuzzy_smc/`)

SMC có độ lợi chuyển mạch η nhân với hệ số mờ theo |s| và |ṡ| (ṡ lấy sai phân có lọc):

| η × | ṡ Nhỏ | ṡ Vừa | ṡ Lớn |
|---|---|---|---|
| s Nhỏ | 0,2 | 0,4 | 0,6 |
| s Vừa | 0,6 | 0,8 | 1,0 |
| s Lớn | 1,0 | 1,3 | 1,6 |

Gần mặt trượt → η nhỏ, giảm rung lệnh; xa → η lớn, kéo về mạnh.

### RBF-SMC (`rbf_smc/`)

SMC + mạng RBF xấp xỉ nhiễu f:
```
a_des = a_r + Λe_v + k s + η sat(s/Φ) − Ŵᵀh(e_p, e_v),     Ŵ̇ = −Γ h s − σΓŴ
```
Từ V = s²/2 + W̃ᵀΓ⁻¹W̃/2 suy ra V̇ = −k s² − η s·sat(s/Φ) ≤ 0 (khi bỏ σ). Vì f̂ gánh phần
nhiễu lớn nên η đặt bằng một nửa SMC gốc.

---

## 7. Bám quỹ đạo mặt đất (báo cáo 4.1.12)

```
[e_x; e_y] = R(−ψ)[X_r − X; Y_r − Y],   e_ψ = ψ_r − ψ
v_cmd = v_r cos e_ψ + k_x e_x + k_ix ∫e_x
ω_cmd = ω_r + v_r (k_y e_y + k_ψ sin e_ψ) + k_iy ∫e_y
ω_out = ω_cmd + k_r (ω_cmd − r) + k_ir ∫(ω_cmd − r)          ← vòng trong, r: gyro (IMU)
ω_L,R = (v_cmd ∓ ω_out χ l_b(φ)) / R_w,     l_b(φ) = a + (b + R_w) cos φ
```
k_x = 2, k_ix = 1, k_y = 6, k_ψ = 4, k_iy = 2 (báo cáo: 4), tích phân chặn ±0,05 m·s;
vòng trong k_r = 1, k_ir = 2, tích phân chặn ±0,5 rad. Đổi ra tốc độ bánh (kèm χ) do
`atmo_morph_drive` làm, tham số `track_scale`.

**Vòng trong tốc độ quay** (thêm so với báo cáo). Nhận dạng từ log Gazebo: robot quay theo
lệnh ω như khâu quán tính bậc 1, τ ≈ 0,3–0,4 s, độ lợi ≈ 0,95, thay đổi theo ma sát.
Chỉ có vòng Kanayama thì phải đợi sai số vị trí tích lũy mới sửa, nên robot lượn sóng quanh
vòng tròn (lệch ngang dao động ±30 mm, chu kỳ 6–8 s); k_iy = 4 làm dao động nặng thêm.
Vòng trong so ω lệnh với gyro và bù ngay phần thiếu/thừa.

| Vòng tròn R = 1 m, lệch ngang RMS | Kanayama (báo cáo) | + vòng trong |
|---|---|---|
| Offline, τ = 0,2–0,5 s, độ lợi 0,75–1,15, nhiễu gyro | 22,5 (xấu nhất 46) mm | 4,0 (xấu nhất 6,8) mm |
| Gazebo + SITL | 36,6–46,0 mm | 10,5–11,1 mm |

Phần còn lại trên SITL (~1 cm, trải đều cả vòng) cỡ nhiễu vị trí ước lượng của EKF.

χ bù trượt ngang khi rẽ kiểu skid-steer (ở φ = 90° vết bánh 0,1 m hẹp hơn chiều dài cơ sở
0,14 m). Đo trên Gazebo: ω lệnh / ω thực = **3,2** (báo cáo dùng 4,4 với mô hình ma sát
MATLAB). Robot thật phải đo lại: chạy vòng tròn, đặt χ = ω lệnh / ω thực.

---

## 8. Kết quả

### Offline (cùng kịch bản: treo 3 m → số 8 A = B = 2 m, 20 s → hạ còn 1 m và gập 0 → 50°)

Sai số vị trí |e_p| (mm). "Có nhiễu": khối lượng +10 %, lực đẩy −5 %, gió 1 m/s² + giật,
trễ motor 30 ms, nhiễu đo.

| Bộ điều khiển | Lý tưởng RMS / max | Có nhiễu RMS / max |
|---|---|---|
| PID | 7,8 / 26,7 | 82,3 / 240,5 |
| SMC | 3,2 / 9,0 | 281,8 / 436,6 |
| ADRC | 8,3 / 25,4 | 48,5 / 188,6 |
| RBF-ADRC | 7,0 / 26 | 44,2 / 176 |
| Fuzzy-ADRC | 6,8 / 20,9 | 46,3 / 173,2 |
| Fuzzy-SMC | 7,5 / 22,8 | 296,3 / 428,2 |
| RBF-SMC | 3,2 / 11,9 | 38,9 / 182,5 |

Giống báo cáo, trong trường hợp lý tưởng SMC tốt hơn PID khoảng 2,5 lần. Khi có sai lệch
mô hình và gió đều, các bộ có ước lượng nhiễu (ADRC, RBF-*) tốt hơn hẳn; SMC và fuzzy-SMC
không có tích phân nên còn sai số tĩnh ~0,3 m.

### Gazebo + SITL (trọn nhiệm vụ, kịch bản mặc định)

Log: `~/AtmoLogs/<bộ>_20261220_13xxxx`. Cả 7 bộ chạy trọn nhiệm vụ, không ABORT, không
bão hòa cánh. "Trên không" bỏ 1 s cuối pha bay (bánh đã chạm đất). Lệch ngang chạy đất
không phụ thuộc bộ bay (cùng Kanayama, χ = 3,2), ghi để kiểm tra.

| Bộ điều khiển | Trên không RMS / max (mm) | roll / pitch max (°) | u TB | Lệch ngang chạy thẳng / vòng tròn RMS (mm) |
|---|---|---|---|---|
| PID | 14,4 / 42,7 | 2,6 / 2,8 | 0,424 | 5,1 / 36,6 |
| SMC | 11,7 / 49,7 | 2,4 / 3,4 | 0,425 | 3,4 / 40,1 |
| ADRC | 11,7 / 45,8 | 1,9 / 3,1 | 0,424 | 6,5 / 46,0 |
| RBF-ADRC | 14,9 / 68,9 | 2,4 / 3,1 | 0,424 | 3,0 / 38,4 |
| Fuzzy-ADRC | 11,2 / 39,6 | 2,1 / 5,6 | 0,424 | 6,4 / 38,8 |
| Fuzzy-SMC | 15,4 / 43,6 | 2,1 / 2,7 | 0,424 | 5,8 / 39,7 |
| RBF-SMC | **10,5** / **39,1** | 2,2 / 2,9 | 0,424 | 5,1 / 39,8 |

Nhận xét:

- Trên SITL mọi bộ đều trong khoảng 10–15 mm vì mô hình Gazebo gần với mô hình điều
  khiển (chỉ lệch lực đẩy ~5 %, đã bù bằng `kT_scale` 0,95). Phần lớn sai số còn lại là
  nhiễu ước lượng EKF và các lần SITL đứng hình 0,4–0,7 s, không phải do luật điều khiển.
- RBF-SMC tốt nhất ở cả SITL lẫn offline có nhiễu; fuzzy-ADRC và ADRC theo sau.
- SMC/fuzzy-SMC tốt trên SITL nhưng kém hẳn khi có sai lệch mô hình lớn (offline): không
  có tích phân hay ước lượng nhiễu.
- Cột chạy đất trong bảng là trước khi có vòng trong tốc độ quay (mục 7). Có vòng trong:
  chạy thẳng 0,1 mm, vòng tròn 10,5 (PID) / 11,1 (RBF-SMC) mm RMS.
- Trước khi đặt χ = 3,2, vòng tròn chạy đất lệch ngang RMS 283 mm (robot quay chậm gấp
  3,2 lần lệnh do bánh trượt ngang).

---

## 9. Lên robot thật

Xem [Fly_with_real_board.md](Fly_with_real_board.md). Những gì cần đo lại:

| Tham số | Cách đo |
|---|---|
| `kT_scale` | treo thử bằng một bộ có tích phân (PID/ADRC), đọc u trung bình; `kT_scale = u_hover mô hình / u đo` (SITL: 0,95) |
| `track_scale` (χ) | chạy vòng tròn; χ = ω lệnh / ω thực |
| `stale_timeout` | 0,3 s (phần cứng không đứng hình như SITL) |
| `pwm_min`, `pwm_max` | theo hiệu chỉnh ESC (`MOT_PWM_MIN/MAX`) |
| URDF | khối lượng, quán tính thật vào `gen_atmo_model.py` rồi sinh lại; bộ điều khiển đọc URDF |
| kịch bản | thu nhỏ `altitude`, `eight_size`, `drive1_length`, `drive2_radius` cho vừa sân |

Giới hạn hiện tại: chưa có MPC; chưa mô hình hiệu ứng mặt đất; ESO/RBF chưa được chỉnh
riêng cho nhiễu đo của IMU thật; phát hiện chạm đất dựa vào độ cao EKF (cần baro/GPS
ổn định, nên thêm cảm biến dòng motor bánh hoặc công tắc chạm nếu có).
