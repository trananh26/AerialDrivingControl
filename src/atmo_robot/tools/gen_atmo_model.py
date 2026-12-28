#!/usr/bin/env python3
"""Sinh mô hình Gazebo cho robot bay–chạy biến hình (giải pháp B, bản 2 kg).

Mọi thông số nằm trong P bên dưới (lấy theo atmo_thong_so.m / Setup_Sim_Robot.m
và tài liệu "Mô hình hóa robot bay–chạy"). Sửa P rồi chạy lại:

    python3 src/atmo_robot/tools/gen_atmo_model.py

Script ghi đè (3 tầng như x500_base → x500 → x500_with_ardupilot):
    models/atmo_base/model.sdf            thân, 2 tay gập, 4 bánh, 4 cánh, cảm biến
    models/atmo/model.sdf                 <include> atmo_base + servo gập + motor bánh
    models/atmo_with_ardupilot/model.sdf  <include> atmo + LiftDrag + ArduPilotPlugin
    models/*/model.config                khai báo để model:// resolve
    models/atmo/meshes/*.stl              vành bánh, vành răng, đai Ω (hình hiển thị)
    urdf/atmo.urdf                       URDF cho RViz/MATLAB (suy ra từ atmo_base)

Hệ trục (giống tài liệu và trang 3D): x trước, y trái, z lên, gốc O ở tâm thân,
ngang trục khớp. Tay s (+1 trái, -1 phải) quay quanh trục x tại y = s·a với
R_A,s(φ) = R_x(-s·φ); φ = 0 bay, φ = π/2 chạy. Khớp gập được khai báo với trục
(-s, 0, 0) để vị trí khớp chính là φ ở cả hai tay.

Đánh số cụm bánh–cánh i = 1..4 (trùng thứ tự motor ArduPilot Quad-X):
    1 trước-phải CCW, 2 sau-trái CCW, 3 trước-trái CW, 4 sau-phải CW.
"""
import math
import os
import struct

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(os.path.dirname(HERE), "models")
PKG = "atmo_robot"

# ── Thông số (SI) ────────────────────────────────────────────────────────────
P = dict(
    a=0.100,          # trục thân -> trục khớp
    b=0.090,          # trục khớp -> tâm bánh
    c=0.140,          # tâm thân -> tâm bánh theo x
    Rw=0.090,         # bán kính vành bánh
    w_rim=0.031,      # bề rộng vành
    t_rim=0.0099,     # độ dày vành (0,11·Rw)
    Rp=0.0762,        # bán kính cánh 6 inch
    z_prop=0.008,     # mặt cánh cao hơn tâm vành (theo trục lực đẩy)
    body=(0.280, 0.129, 0.060),
    m_base=1.000,
    I_base=(2.5e-3, 6.8e-3, 8.5e-3),
    m_arm=0.495,      # cả tay, gồm 2 vành bánh (tách riêng bên dưới)
    I_arm=(1.0e-3, 8.6e-3, 9.4e-3),
    m_w=0.090,        # một vành bánh
    m_rotor=0.008,
    I_rotor=(7.7e-6, 7.7e-6, 15e-6),
    kT=13.0,          # lực đẩy tối đa một cánh, N
    kM=0.013,         # mô-men cản / lực đẩy, m
    omega_sim=838.0,  # tốc độ cánh tối đa trong mô phỏng (rad/s), như mẫu iris của ardupilot_gazebo
    tau_servo=3.43,   # 35 kgf·cm
    phidot_max=math.pi / 4,
    G=6.3, eta_b=0.8,
    tau_wm_stall=0.294,      # motor bánh kẹt 3 kgf·cm
    w_wheel_max=1000 * 2 * math.pi / 60 / 6.3,   # ≈ 16,6 rad/s ở bánh
    mu=0.8,
    n_tire=36,       # số cầu tạo biên dạng lốp (độ gợn khi lăn ≈ 0,2 mm)
)
# Cụm i: (f trước/sau, s trái/phải, σ chiều quay +1 = CCW nhìn từ trên)
CUM = {1: (+1, -1, +1), 2: (-1, +1, +1), 3: (+1, +1, -1), 4: (-1, -1, -1)}
SIDE = {+1: "left", -1: "right"}

# ── Tính phụ trợ ─────────────────────────────────────────────────────────────
Ro, Ri, hR = P["Rw"], P["Rw"] - P["t_rim"], P["w_rim"]
I_w_axis = P["m_w"] * (Ro**2 + Ri**2) / 2
I_w_diam = P["m_w"] * (3 * (Ro**2 + Ri**2) + hR**2) / 12
m_plate = P["m_arm"] - 2 * P["m_w"]
# Tách quán tính 2 vành ra khỏi I_arm (quanh tâm khối tay, trên DE cách khớp b)
I_plate = (
    P["I_arm"][0] - 2 * I_w_diam,
    P["I_arm"][1] - 2 * (I_w_diam + P["m_w"] * P["c"] ** 2),
    P["I_arm"][2] - 2 * (I_w_axis + P["m_w"] * P["c"] ** 2),
)
assert min(I_plate) > 0, I_plate

# LiftDrag: mỗi cánh 2 lá, điểm áp lực cách trục r_cp; ở chế độ quay thuần
# α = a0 nên T = 2·½ρ(ωr)²·A·cla·a0 và M/T = (cda/cla)·r_cp.
rho, a0, cla, r_cp = 1.2041, 0.3, 4.25, 0.1
V = P["omega_sim"] * r_cp
area = P["kT"] / (rho * V**2 * cla * a0)
cda = P["kM"] / r_cp * cla

# Bộ đai Ω (mm, giống trang 3D): puly bánh 126T, motor 20T, 2 puly căng Ø16
mm = 1e-3
rp_g = 126 * 2 / (2 * math.pi) * mm
rm_g = 20 * 2 / (2 * math.pi) * mm
ri_g = 8 * mm
Lin = P["b"] - rp_g
xi, di, dm = rm_g + ri_g, Lin - ri_g, Lin - 20 * mm
hw = hR / 2
nb = -(hw + 5 * mm)          # cao độ đai/vành răng trong hệ tay
o = hw + 12 * mm             # tấm tay nằm dưới mặt phẳng tâm bánh
wB = P["body"][1] / 2


def f(x):
    return f"{x:.6g}"


def vec(*v):
    return " ".join(f(x) for x in v)


# ── STL ──────────────────────────────────────────────────────────────────────
def write_stl(path, tris):
    """STL nhị phân, mỗi tam giác ghi cả hai mặt để không bị cull."""
    with open(path, "wb") as fp:
        fp.write(b"atmo_robot gen_atmo_model.py".ljust(80, b" "))
        fp.write(struct.pack("<I", 2 * len(tris)))
        for t in tris:
            for tri in (t, (t[0], t[2], t[1])):
                ux, uy, uz = (tri[1][k] - tri[0][k] for k in range(3))
                vx, vy, vz = (tri[2][k] - tri[0][k] for k in range(3))
                n = (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx)
                ln = math.sqrt(sum(x * x for x in n)) or 1.0
                fp.write(struct.pack("<3f", *(x / ln for x in n)))
                for p in tri:
                    fp.write(struct.pack("<3f", *p))
                fp.write(b"\0\0")


def ring_tris(ro, ri, h, n=96):
    """Tam giác của vành trụ rỗng (bán kính ngoài ro, trong ri, cao h), cả hai mặt."""
    tris = []
    for k in range(n):
        t0, t1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        c0, s0, c1, s1 = math.cos(t0), math.sin(t0), math.cos(t1), math.sin(t1)
        for r in (ro, ri):
            a, b = (r * c0, r * s0, -h / 2), (r * c1, r * s1, -h / 2)
            c, d = (r * c1, r * s1, h / 2), (r * c0, r * s0, h / 2)
            tris += [(a, b, c), (a, c, d)]
        for z in (-h / 2, h / 2):
            a, b = (ri * c0, ri * s0, z), (ro * c0, ro * s0, z)
            c, d = (ro * c1, ro * s1, z), (ri * c1, ri * s1, z)
            tris += [(a, b, c), (a, c, d)]
    return tris


def arc(cx, cy, r, t0, t1, n=24):
    return [(cx + r * math.cos(t0 + (t1 - t0) * k / (n - 1)),
             cy + r * math.sin(t0 + (t1 - t0) * k / (n - 1))) for k in range(n)]


def belt_tris(s, w=6 * mm, th=1.6 * mm):
    c, b, pi = P["c"], P["b"], math.pi
    pts = (arc(c, b, rp_g, -pi / 2, pi / 2) + arc(-c, b, rp_g, pi / 2, 3 * pi / 2)
           + arc(-xi, di, ri_g, pi / 2, 0) + arc(0, dm, rm_g, pi, 2 * pi)
           + arc(xi, di, ri_g, pi, pi / 2) + [(c, Lin)])
    tris = []
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        L = math.hypot(x2 - x1, y2 - y1)
        if L < 1e-9:
            continue
        nx, ny = -(y2 - y1) / L * th / 2, (x2 - x1) / L * th / 2
        for sg in (+1, -1):
            a = (x1 + sg * nx, s * (y1 + sg * ny), nb - w / 2)
            bb = (x2 + sg * nx, s * (y2 + sg * ny), nb - w / 2)
            cc = (x2 + sg * nx, s * (y2 + sg * ny), nb + w / 2)
            d = (x1 + sg * nx, s * (y1 + sg * ny), nb + w / 2)
            tris += [(a, bb, cc), (a, cc, d)]
    return tris


# ── SDF ──────────────────────────────────────────────────────────────────────
COL = dict(body="0.24 0.26 0.30", bat="0.18 0.54 0.30", hinge="0.75 0.54 0.18",
           arm="0.60 0.65 0.72", rim="0.11 0.12 0.13", motor="0.54 0.57 0.61",
           prop="0.16 0.50 0.83", prop_cw="0.85 0.30 0.20", servo="0.15 0.27 0.66",
           dm="0.88 0.15 0.18", belt="1.0 0.78 0.10")


def mat(c):
    return (f"<material><ambient>{COL[c]} 1</ambient><diffuse>{COL[c]} 1</diffuse>"
            f"<specular>0.2 0.2 0.2 1</specular></material>")


def vis(name, geom, color, pose=(0, 0, 0, 0, 0, 0)):
    return (f'      <visual name="{name}"><pose>{vec(*pose)}</pose>'
            f"<geometry>{geom}</geometry>{mat(color)}</visual>\n")


def box(x, y, z):
    return f"<box><size>{vec(x, y, z)}</size></box>"


def cyl(r, h):
    return f"<cylinder><radius>{f(r)}</radius><length>{f(h)}</length></cylinder>"


def mesh(name):
    return f"<mesh><uri>package://{PKG}/models/atmo/meshes/{name}</uri></mesh>"


def inertial(m, I, pose=(0, 0, 0)):
    return (f"      <inertial><pose>{vec(*pose, 0, 0, 0)}</pose><mass>{f(m)}</mass>"
            f"<inertia><ixx>{f(I[0])}</ixx><ixy>0</ixy><ixz>0</ixz>"
            f"<iyy>{f(I[1])}</iyy><iyz>0</iyz><izz>{f(I[2])}</izz></inertia></inertial>\n")


SENSORS = """
      <!-- IMU xoay 180° quanh x: ArduPilot cần hệ z-xuống (xem doc/GHI_CHU_MO_HINH_GAZEBO.md, mục 1).
           Chỉ IMU là bắt buộc: ArduPilotPlugin đọc base_link::imu_sensor (imuName) và đăng ký
           topic IMU; air_pressure/magnetometer/navsat không được plugin hay bridge dùng. -->
      <sensor name="imu_sensor" type="imu">
        <gz_frame_id>base_link</gz_frame_id>
        <pose degrees="true">0 0 0 180 0 0</pose>
        <always_on>1</always_on>
        <update_rate>250</update_rate>
        <imu>
          <angular_velocity>
            <x><noise type="gaussian"><stddev>0.0008726646</stddev></noise></x>
            <y><noise type="gaussian"><stddev>0.0008726646</stddev></noise></y>
            <z><noise type="gaussian"><stddev>0.0008726646</stddev></noise></z>
          </angular_velocity>
          <linear_acceleration>
            <x><noise type="gaussian"><stddev>0.00637</stddev></noise></x>
            <y><noise type="gaussian"><stddev>0.00637</stddev></noise></y>
            <z><noise type="gaussian"><stddev>0.00686</stddev></noise></z>
          </linear_acceleration>
        </imu>
      </sensor>
"""


def base_link():
    a, c = P["a"], P["c"]
    L, W, H = P["body"]
    s = '    <link name="base_link">\n'
    s += inertial(P["m_base"], P["I_base"])
    s += vis("body", box(L, W, H), "body")
    s += vis("battery", box(0.075, 0.038, 0.045), "bat", (0.010, 0, H / 2 + 0.0225, 0, 0, 0))
    s += vis("gps", cyl(0.018, 0.008), "bat", (0.075, 0, H / 2 + 0.072, 0, 0, 0))
    for sd in (+1, -1):
        s += vis(f"servo_{SIDE[sd]}", box(0.040, 0.020, 0.040), "servo",
                 (0, sd * (wB - 0.012), 0, 0, 0, 0))
    s += (f'      <collision name="body_collision"><geometry>{box(L, W, H)}</geometry>'
          f"<surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface>"
          f"</collision>\n")
    s += SENSORS
    s += "    </link>\n"
    return s


def arm(sd):
    a, b, c = P["a"], P["b"], P["c"]
    side = SIDE[sd]
    xg, x2 = c - P["Rp"] - 0.004, c - 0.042
    s = f'    <link name="arm_{side}">\n      <pose>{vec(0, sd * a, 0, 0, 0, 0)}</pose>\n'
    s += inertial(m_plate, I_plate, (0, sd * b, 0))
    s += vis("axle", cyl(0.005, 2 * (c - 0.055)), "hinge", (0, 0, 0, 0, math.pi / 2, 0))
    s += vis("plate", box(2 * xg, b, 0.003), "arm", (0, sd * (0.010 + b) / 2, -o, 0, 0, 0))
    for fx in (+1, -1):
        # motor cánh 2306 (stator đứng yên trên tay)
        s += vis(f"prop_motor_{fx:+d}", cyl(0.015, 0.018), "motor",
                 (fx * c, sd * b, -0.005, 0, 0, 0))
    s += vis("wheel_motor", cyl(0.0125, 0.034), "dm", (0, sd * dm, 0.001, 0, 0, 0))
    s += vis("motor_pulley", cyl(rm_g, 0.007), "belt", (0, sd * dm, nb, 0, 0, 0))
    s += vis("belt", mesh(f"belt_{side}.stl"), "belt")
    s += "    </link>\n"
    s += f"""    <joint name="fold_{side}_joint" type="revolute">
      <parent>base_link</parent>
      <child>arm_{side}</child>
      <axis>
        <xyz>{vec(-sd, 0, 0)}</xyz>
        <limit><lower>-0.02</lower><upper>{f(math.pi / 2 + 0.02)}</upper>
          <effort>{f(P['tau_servo'])}</effort><velocity>{f(P['phidot_max'])}</velocity></limit>
        <dynamics><damping>0.02</damping><friction>0.0</friction></dynamics>
      </axis>
    </joint>
"""
    return s


def cluster(i):
    fx, sd, sg = CUM[i]
    side = SIDE[sd]
    b, c = P["b"], P["c"]
    pos = (fx * c, sd * b, 0)
    # Bánh: trục quay = z tay, đặt dấu s để ω > 0 là chạy tới ở φ = π/2
    s = f"""    <link name="wheel_{i}">
      <pose relative_to="arm_{side}">{vec(*pos, 0, 0, 0)}</pose>
"""
    s += inertial(P["m_w"], (I_w_diam, I_w_diam, I_w_axis))
    s += vis("rim", mesh("rim.stl"), "rim")
    s += vis("ring_gear", mesh("ring_gear.stl"), "belt", (0, 0, nb, 0, 0, 0))
    L = Ri - 0.016
    for k in range(3):
        t = 2 * math.pi * k / 3 + math.pi / 6
        r = 0.016 + L / 2
        s += vis(f"spoke_{k}", box(L, 0.004, 0.003), "rim",
                 (r * math.cos(t), r * math.sin(t), -(hw - 0.0015), 0, 0, t))
    # Va chạm vành: vòng cầu bán kính w/2 (biên dạng lốp tròn). Hình trụ/mesh lụa
    # cho pháp tuyến sai ở mép khi vành nghiêng và làm cơ cấu gập tự hãm trên đất
    # (kẹt ở φ ≈ 0.65 rad dù τ_servo = 3.43 N·m); vòng cầu cho tiếp xúc trơn.
    rt = hR / 2
    surf = (f"<surface><friction><ode><mu>{f(P['mu'])}</mu><mu2>{f(P['mu'])}</mu2>"
            f"</ode></friction></surface>")
    for k in range(P["n_tire"]):
        t = 2 * math.pi * k / P["n_tire"]
        s += (f'      <collision name="tire_{k}"><pose>{vec((Ro - rt) * math.cos(t), (Ro - rt) * math.sin(t), 0, 0, 0, 0)}</pose>'
              f"<geometry><sphere><radius>{f(rt)}</radius></sphere></geometry>{surf}</collision>\n")
    s += f"""    </link>
    <joint name="wheel_{i}_joint" type="revolute">
      <parent>arm_{side}</parent>
      <child>wheel_{i}</child>
      <axis>
        <xyz>{vec(0, 0, sd)}</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>0.001</damping></dynamics>
      </axis>
    </joint>
"""
    # Cánh: trục lực đẩy = z tay
    pcol = "prop" if sg > 0 else "prop_cw"
    s += f"""    <link name="rotor_{i}">
      <pose relative_to="arm_{side}">{vec(*pos[:2], P['z_prop'], 0, 0, 0)}</pose>
"""
    s += inertial(P["m_rotor"], P["I_rotor"])
    s += vis("hub", cyl(0.009, 0.010), "motor")
    s += vis("blades", box(2 * P["Rp"], 0.014, 0.002), pcol, (0, 0, 0, 0.2 * sg, 0, math.pi / 4))
    s += f"""    </link>
    <joint name="rotor_{i}_joint" type="revolute">
      <parent>arm_{side}</parent>
      <child>rotor_{i}</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><damping>0.0001</damping></dynamics>
      </axis>
    </joint>
"""
    return s


def actuators():
    """Servo gập (vị trí, giới hạn mô-men 35 kgf·cm) và motor bánh (tốc độ)."""
    s = "\n    <!-- Servo gập: lệnh góc φ (rad) trên /model/atmo/fold_<side>/cmd_pos -->\n"
    for sd in (+1, -1):
        side = SIDE[sd]
        s += f"""    <plugin filename="gz-sim-joint-position-controller-system"
      name="gz::sim::systems::JointPositionController">
      <joint_name>fold_{side}_joint</joint_name>
      <topic>/model/atmo/fold_{side}/cmd_pos</topic>
      <p_gain>60</p_gain>
      <i_gain>20</i_gain>
      <d_gain>0.8</d_gain>
      <i_max>1.5</i_max>
      <i_min>-1.5</i_min>
      <cmd_max>{f(P['tau_servo'])}</cmd_max>
      <cmd_min>{f(-P['tau_servo'])}</cmd_min>
      <initial_position>0</initial_position>
    </plugin>
"""
    tau_w = P["tau_wm_stall"] * P["G"] * P["eta_b"] / 2   # mỗi bánh
    s += ("\n    <!-- Motor bánh: 1 motor/bên kéo 2 bánh qua đai, lệnh tốc độ bánh (rad/s)\n"
          "         trên /model/atmo/wheel_<side>/cmd_vel; mô-men mỗi bánh giới hạn "
          f"τ_kẹt·G·η/2 = {tau_w:.2f} N·m -->\n")
    for i, (fx, sd, sg) in CUM.items():
        side = SIDE[sd]
        s += f"""    <plugin filename="gz-sim-joint-controller-system"
      name="gz::sim::systems::JointController">
      <joint_name>wheel_{i}_joint</joint_name>
      <topic>/model/atmo/wheel_{side}/cmd_vel</topic>
      <use_force_commands>true</use_force_commands>
      <p_gain>0.05</p_gain>
      <i_gain>0.2</i_gain>
      <i_max>0.5</i_max>
      <i_min>-0.5</i_min>
      <cmd_max>{f(tau_w)}</cmd_max>
      <cmd_min>{f(-tau_w)}</cmd_min>
    </plugin>
"""
    return s


HEADER = """<?xml version="1.0"?>
<!-- TỰ SINH bởi src/atmo_robot/tools/gen_atmo_model.py — sửa thông số ở đó rồi chạy lại. -->
"""


def indented(text, n=4):
    """Thụt toàn bộ khối XML thêm n khoảng trắng (nội dung <include merge="true">)."""
    pad = " " * n
    return "".join(pad + line if line.strip() else line for line in text.splitlines(True))


def pretty_sdf(sdf_text):
    """In XML nhiều dòng, thụt lề 2 khoảng trắng. Giữ nguyên prolog (khai báo XML +
    comment đầu file) và mọi comment bên trong; chỉ thay đổi khoảng trắng."""
    import xml.etree.ElementTree as ET
    head, body = sdf_text.split("<sdf", 1)
    body = "<sdf" + body
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.fromstring(body, parser=parser)
    ET.indent(root, space="  ")
    return head + ET.tostring(root, encoding="unicode") + "\n"


def model_base_sdf():
    """Tầng cơ khí + cảm biến (tương đương x500_base): khâu, khớp, va chạm, IMU."""
    s = HEADER + '<sdf version="1.9">\n  <model name="atmo_base">\n    <self_collide>false</self_collide>\n'
    s += base_link()
    for sd in (+1, -1):
        s += arm(sd)
    for i in CUM:
        s += cluster(i)
    s += "  </model>\n</sdf>\n"
    return s


def model_sdf():
    """Tầng actuator (tương đương x500): <include> atmo_base + servo gập + motor bánh."""
    s = HEADER + """<sdf version="1.9">
  <model name="atmo">
    <include merge="true">
      <uri>model://atmo_base</uri>
    </include>
"""
    s += indented(actuators(), 4)
    s += "  </model>\n</sdf>\n"
    return s


MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>{name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>{desc}</description>
</model>
"""


def liftdrag(i, cp, fwd):
    return f"""    <plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">
      <a0>{a0}</a0><alpha_stall>1.4</alpha_stall>
      <cla>{cla}</cla><cda>{f(cda)}</cda><cma>0.0</cma>
      <cla_stall>-0.025</cla_stall><cda_stall>0.0</cda_stall><cma_stall>0.0</cma_stall>
      <area>{f(area)}</area>
      <air_density>{rho}</air_density>
      <cp>{f(cp)} 0 0</cp>
      <forward>0 {fwd:d} 0</forward>
      <upward>0 0 1</upward>
      <link_name>rotor_{i}</link_name>
    </plugin>
"""


def control(ch, i, sg):
    pos = {1: "trước-phải", 2: "sau-trái", 3: "trước-trái", 4: "sau-phải"}[i]
    return f"""      <!-- SERVO{ch + 1} = motor {i}: {pos}, {'CCW' if sg > 0 else 'CW'} -->
      <control channel="{ch}">
        <jointName>rotor_{i}_joint</jointName>
        <useForce>1</useForce>
        <multiplier>{f(sg * P['omega_sim'])}</multiplier>
        <offset>0</offset>
        <servo_min>1100</servo_min>
        <servo_max>1900</servo_max>
        <type>VELOCITY</type>
        <p_gain>0.008</p_gain>
        <i_gain>0</i_gain>
        <d_gain>0</d_gain>
        <i_max>0</i_max>
        <i_min>0</i_min>
        <cmd_max>2.5</cmd_max>
        <cmd_min>-2.5</cmd_min>
        <controlVelocitySlowdownSim>1</controlVelocitySlowdownSim>
      </control>
"""


def with_ardupilot_sdf():
    s = HEADER + """<sdf version="1.9">
  <model name="atmo_with_ardupilot">
    <include merge="true">
      <uri>model://atmo</uri>
    </include>

    <plugin filename="gz-sim-joint-state-publisher-system"
      name="gz::sim::systems::JointStatePublisher"/>
    <plugin filename="gz-sim-odometry-publisher-system"
      name="gz::sim::systems::OdometryPublisher">
      <odom_frame>odom</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <dimensions>3</dimensions>
    </plugin>

"""
    s += (f"    <!-- Cánh: 2 lá LiftDrag/cánh, area={area:.5g} cho k̄_T = {P['kT']} N ở "
          f"{P['omega_sim']} rad/s; cda={cda:.4g} cho k̄_M = {P['kM']} m -->\n")
    for i, (fx, sd, sg) in CUM.items():
        s += liftdrag(i, +r_cp, +sg) + liftdrag(i, -r_cp, -sg)
    s += """
    <plugin name="ArduPilotPlugin" filename="ArduPilotPlugin">
      <fdm_addr>127.0.0.1</fdm_addr>
      <fdm_port_in>9002</fdm_port_in>
      <connectionTimeoutMaxCount>5</connectionTimeoutMaxCount>
      <lock_step>1</lock_step>
      <no_time_sync>1</no_time_sync>
      <have_32_channels>0</have_32_channels>
      <modelXYZToAirplaneXForwardZDown degrees="true">0 0 0 180 0 0</modelXYZToAirplaneXForwardZDown>
      <gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>
      <imuName>base_link::imu_sensor</imuName>
"""
    for ch, i in enumerate((1, 2, 3, 4)):
        s += control(ch, i, CUM[i][2])
    s += "    </plugin>\n  </model>\n</sdf>\n"
    return s


# ── URDF (chuyển từ SDF vừa sinh để hai file luôn khớp) ──────────────────────
def sdf_to_urdf(sdf_text):
    """URDF cho ROS (robot_state_publisher, RViz, MoveIt), MATLAB importrobot,
    PyBullet, Isaac… Chỉ phần cơ khí; cảm biến là các khâu cố định, plugin Gazebo
    và ArduPilot không có trong URDF."""
    import xml.etree.ElementTree as ET
    m = ET.fromstring(sdf_text).find("model")
    nums = lambda t: [float(x) for x in (t or "0 0 0 0 0 0").split()]

    def pose(el):
        pe = el.find("pose")
        return nums(pe.text if pe is not None else None)

    def origin(pz):
        return f'<origin xyz="{vec(*pz[:3])}" rpy="{vec(*pz[3:])}"/>'

    def geom(g):
        c = list(g)[0]
        if c.tag == "box":
            return f'<box size="{c.find("size").text}"/>'
        if c.tag == "cylinder":
            return (f'<cylinder radius="{c.find("radius").text}" '
                    f'length="{c.find("length").text}"/>')
        if c.tag == "sphere":
            return f'<sphere radius="{c.find("radius").text}"/>'
        return f'<mesh filename="{c.find("uri").text}"/>'

    colors = {}
    links, joints = [], []
    for L in m.findall("link"):
        name = L.get("name")
        out = [f'  <link name="{name}">']
        ine = L.find("inertial")
        I = {k: ine.find("inertia").find(k).text for k in
             ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        inr = " ".join(f'{k}="{v}"' for k, v in I.items())
        inertial_xml = (f'<inertial>{origin(pose(ine))}<mass value="{ine.find("mass").text}"/>'
                        f'<inertia {inr}/></inertial>')
        if name == "base_link":
            # KDL không nhận quán tính ở khâu gốc: đặt vào khâu con cố định
            links.append(f'  <link name="base_inertia">{inertial_xml}</link>')
            joints.append('  <joint name="base_inertia_joint" type="fixed"><parent link="base_link"/>'
                          '<child link="base_inertia"/><origin xyz="0 0 0" rpy="0 0 0"/></joint>')
        else:
            out.append("    " + inertial_xml)
        for V in L.findall("visual"):
            rgba = V.find("material").find("diffuse").text
            cname = colors.setdefault(rgba, f"atmo_{len(colors)}")
            out.append(f'    <visual name="{V.get("name")}">{origin(pose(V))}'
                       f'<geometry>{geom(V.find("geometry"))}</geometry>'
                       f'<material name="{cname}"/></visual>')
        for C in L.findall("collision"):
            out.append(f'    <collision name="{C.get("name")}">{origin(pose(C))}'
                       f'<geometry>{geom(C.find("geometry"))}</geometry></collision>')
        out.append("  </link>")
        links.append("\n".join(out))

    # Mọi khâu chỉ tịnh tiến so với khâu cha (không quay) ở cấu hình φ = 0
    mimic = {"wheel_3_joint": "wheel_2_joint", "wheel_4_joint": "wheel_1_joint"}
    for J in m.findall("joint"):
        name, child = J.get("name"), J.find("child").text
        parent = J.find("parent").text
        cp = pose(m.find(f"link[@name='{child}']"))
        lim = J.find("axis").find("limit")
        lo, hi = float(lim.find("lower").text), float(lim.find("upper").text)
        cont = hi > 1e6
        damp = J.find("axis").find("dynamics").find("damping").text
        s = (f'  <joint name="{name}" type="{"continuous" if cont else "revolute"}">\n'
             f'    <parent link="{parent}"/><child link="{child}"/>\n'
             f'    {origin(cp[:3] + [0, 0, 0])}<axis xyz="{J.find("axis").find("xyz").text}"/>\n')
        if not cont:
            s += (f'    <limit lower="{f(lo)}" upper="{f(hi)}" effort="{lim.find("effort").text}" '
                  f'velocity="{lim.find("velocity").text}"/>\n')
        elif name.startswith("wheel"):
            s += (f'    <limit effort="{f(P["tau_wm_stall"] * P["G"] * P["eta_b"] / 2)}" '
                  f'velocity="{f(P["w_wheel_max"])}"/>\n')
        s += f'    <dynamics damping="{damp}"/>\n'
        if name in mimic:   # 2 bánh cùng bên nối đai: 1 encoder/bên là đủ
            s += f'    <mimic joint="{mimic[name]}" multiplier="1" offset="0"/>\n'
        s += "  </joint>"
        joints.append(s)

    # Khâu cảm biến (đặt theo vị trí thật trên thân; IMU theo REP-103: x trước, z lên)
    H = P["body"][2]
    sensors = [("imu_link", (0, 0, 0)), ("gps_link", (0.075, 0, H / 2 + 0.072)),
               ("fcu_link", (-0.070, 0, H / 2 + 0.010))]
    for nm, xyz in sensors:
        links.append(f'  <link name="{nm}"/>')
        joints.append(f'  <joint name="{nm}_joint" type="fixed"><parent link="base_link"/>'
                      f'<child link="{nm}"/><origin xyz="{vec(*xyz)}" rpy="0 0 0"/></joint>')

    mats = "\n".join(f'  <material name="{n}"><color rgba="{c}"/></material>'
                     for c, n in colors.items())
    gz = "\n".join(
        f'  <gazebo reference="wheel_{i}"><mu1>{f(P["mu"])}</mu1><mu2>{f(P["mu"])}</mu2></gazebo>'
        for i in CUM)
    return (f'<?xml version="1.0"?>\n'
            f'<!-- TỰ SINH bởi src/atmo_robot/tools/gen_atmo_model.py từ models/atmo/model.sdf.\n'
            f'     Robot bay–chạy biến hình, giải pháp B, bản 2 kg. Đơn vị SI.\n'
            f'     Hệ trục: x trước, y trái, z lên; gốc base_link ở tâm thân, ngang trục khớp.\n'
            f'     Khớp: fold_left/right_joint = φ (0 bay, π/2 chạy); wheel_i_joint > 0 là chạy tới\n'
            f'     khi φ = π/2; rotor_i_joint quay quanh trục lực đẩy (1, 2 CCW; 3, 4 CW).\n'
            f'     Bánh 3 mimic bánh 2 (trái), bánh 4 mimic bánh 1 (phải): mỗi bên 1 motor + đai.\n'
            f'     Mesh dùng package://{PKG}/... (MATLAB: importrobot(..., "MeshPath", ...)). -->\n'
            f'<robot name="atmo">\n{mats}\n\n' + "\n\n".join(links) + "\n\n"
            + "\n\n".join(joints) + f"\n\n{gz}\n</robot>\n")


def main():
    md = os.path.join(MODELS, "atmo", "meshes")
    os.makedirs(md, exist_ok=True)
    write_stl(os.path.join(md, "rim.stl"), ring_tris(Ro, Ri, hR))
    write_stl(os.path.join(md, "ring_gear.stl"), ring_tris(rp_g, rp_g - 0.006, 0.006, 72))
    for sd in (+1, -1):
        write_stl(os.path.join(md, f"belt_{SIDE[sd]}.stl"), belt_tris(sd))

    # 3 tầng SDF: atmo_base (cơ khí) → atmo (actuator) → atmo_with_ardupilot (SITL)
    layers = {
        "atmo_base": (model_base_sdf(),
                      "Robot bay–chạy biến hình: thân, tay gập, bánh, cánh, cảm biến (cơ khí thuần)."),
        "atmo": (model_sdf(),
                 "Robot bay–chạy biến hình: atmo_base + servo gập và motor bánh."),
        "atmo_with_ardupilot": (with_ardupilot_sdf(),
                                "Robot bay–chạy biến hình: atmo + LiftDrag và ArduPilotPlugin (SITL)."),
    }
    for name, (sdf_text, desc) in layers.items():
        d = os.path.join(MODELS, name)
        os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, "model.sdf"), "w") as fp:
            fp.write(pretty_sdf(sdf_text))
        with open(os.path.join(d, "model.config"), "w") as fp:
            fp.write(MODEL_CONFIG.format(name=name, desc=desc))

    urdf_dir = os.path.join(os.path.dirname(MODELS), "urdf")
    os.makedirs(urdf_dir, exist_ok=True)
    with open(os.path.join(urdf_dir, "atmo.urdf"), "w") as fp:
        fp.write(sdf_to_urdf(model_base_sdf()))
    m = P["m_base"] + 2 * P["m_arm"] + 4 * P["m_rotor"]
    print(f"m = {m:.3f} kg, tấm tay {m_plate:.3f} kg, I_tấm = {I_plate}")
    print(f"LiftDrag area = {area:.5g} m², cda = {cda:.4g}")
    print(f"u_hover(φ=0) ≈ {m * 9.81 / (4 * P['kT']):.2f} lực đẩy tối đa")


if __name__ == "__main__":
    main()
