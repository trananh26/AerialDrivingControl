#!/usr/bin/env python3
"""Node nhiệm vụ đa chế độ cho robot bay–chạy (báo cáo mục 4.1.11, bảng 4.6):

    CHẠY ĐẤT 1 → MỞ TAY → ARM → CẤT CÁNH (lực đẩy đều) → BAY → CHẠM ĐẤT
    → ĐÁP (giảm lực đều) → GẬP TAY → CHẠY ĐẤT 2 (vòng tròn) → XONG

    ros2 run atmo_control atmo_mission --ros-args -r __ns:=/atmo -p controller:=pid
    (thường chạy qua: ros2 launch atmo_control sim_mission.launch.py controller:=smc)

Bộ điều khiển bay chọn bằng tham số `controller` (xem registry.py). Mọi bộ dùng chung
phần còn lại: máy trạng thái, quỹ đạo, phân bổ theo φ, bám mặt đất, an toàn, log.

Đường lệnh:
  4 motor cánh  : u → PWM → /mavros/rc/override CH9..12, CH13 = 2000 → Lua
                  atmo_passthrough.lua → SERVO1..4 (ArduPilot chỉ còn làm EKF + an toàn)
  gập, bánh     : phi_ref, cmd_vel → atmo_morph_drive (gói atmo_robot)
  trạng thái    : /mavros/local_position/{pose,velocity_local} (ENU), /mavros/imu/data,
                  phi (φ đo, từ atmo_morph_drive; joint_states của Gazebo tới 1 kHz, quá tải Python)
  cho RViz      : planned_path (quỹ đạo dự định của pha hiện tại), reference (điểm tham chiếu),
                  mission_phase — hệ "map" của MAVROS; xem tools/viz_node.py
"""
from __future__ import annotations

import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from mavros_msgs.msg import OverrideRCIn, State
from mavros_msgs.srv import CommandBool, CommandLong, MessageInterval, SetMode
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64, String

from ..registry import make_controller
from .flight import Reference, State as XState
from .geometry import quat_to_rot, rot_to_euler
from .ground_tracker import GroundTracker
from .mission_log import MissionLog
from .model import AtmoModel, ground_height
from .rc_override import motor_override, release_override
from .trajectory import Hold, Lemniscate, Quintic, Sequence, SpeedProfile

PHI_DRIVE = math.pi / 2
FORCE_DISARM = 21196.0

STREAM_RATES = ((31, 100.0), (32, 50.0), (30, 50.0))   # ATTITUDE_QUATERNION, LOCAL_POSITION_NED, ATTITUDE
VIZ_DIVIDER = 5                                       # phát tham chiếu 100/5 = 20 Hz cho RViz


class Ph:
    WAIT = "WAIT"             # chờ MAVROS, trạng thái, φ
    DRIVE1 = "DRIVE1"         # chạy thẳng trên đất
    UNFOLD = "UNFOLD"         # mở tay π/2 → φ cất cánh
    ARM = "ARM"               # GUIDED + arm, motor đứng yên (u = 0)
    SPINUP = "SPINUP"         # lực đẩy đều tăng dần tới khi rời đất
    FLY = "FLY"               # bộ điều khiển bay
    LAND = "LAND"             # chạm đất: lực đẩy đều giảm về 0
    FOLD = "FOLD"             # disarm, gập tay lên π/2
    DRIVE2 = "DRIVE2"         # chạy vòng tròn
    DONE = "DONE"
    ABORT = "ABORT"


GROUND_PHASES = {Ph.WAIT, Ph.DRIVE1, Ph.UNFOLD, Ph.ARM, Ph.LAND, Ph.FOLD, Ph.DRIVE2, Ph.DONE}
MOTOR_PHASES = {Ph.ARM, Ph.SPINUP, Ph.FLY, Ph.LAND}
END_PHASES = (Ph.DONE, Ph.ABORT)
DRIVE_PHASES = (Ph.DRIVE1, Ph.DRIVE2)


class AtmoMission(Node):
    def __init__(self):
        super().__init__("atmo_mission")
        p = self.declare_parameter
        self.ctrl_name = p("controller", "pid").value
        self.rate = p("rate", 100.0).value
        mav = p("mavros_ns", "/mavros").value.rstrip("/")
        self._declare_scenario(p)
        self._declare_limits(p)

        self.model = AtmoModel(p("sdf", "").value or None)
        self.ctrl = make_controller(self.ctrl_name, self.model)
        self.tracker = GroundTracker()

        self._init_state()
        self._init_ros(mav)
        self._init_mission()

        self.dt = 1.0 / self.rate
        self._dbg = p("debug_timing", False).value
        self._w_last = time.perf_counter()
        self.create_timer(self.dt, self.step)
        self.get_logger().info(f"Bộ điều khiển bay: {self.ctrl_name}; kịch bản: chạy {self.drive1_len} m"
                               f" → bay {self.path} ở {self.altitude} m → chạy vòng R = {self.circle_r} m")

    # ── tham số ──
    def _declare_scenario(self, p):
        """Kịch bản (mặc định thu nhỏ từ bảng 4.9 cho đường băng Gazebo)."""
        self.drive1_len = p("drive1_length", 2.0).value          # m, 0 = bỏ
        self.drive_speed = p("drive_speed", 0.2).value           # m/s
        self.drive_accel = p("drive_accel", 0.5).value           # m/s²
        self.phi_takeoff = p("takeoff_phi", 0).value
        self.altitude = p("altitude", 2.0).value                 # m trên mặt đất
        self.climb_time = p("climb_time", 6.0).value
        self.path = p("flight_path", "eight").value              # eight | hover
        self.eight_size = p("eight_size", 1.5).value             # A = B (m)
        self.eight_time = p("eight_time", 20.0).value
        self.hover_time = p("hover_time", 8.0).value
        self.phi_land = p("land_phi", 0).value
        self.descent_time = p("descent_time", 10.0).value
        self.touch_margin = p("touch_margin", 0.15).value        # điểm ảo dưới mức chạm
        self.circle_r = p("drive2_radius", 1.0).value            # m, > 0 rẽ trái, 0 = bỏ
        self.circle_laps = p("drive2_laps", 1.0).value

    def _declare_limits(self, p):
        self.spin_factor = p("spinup_factor", 1.15).value        # × u_hover(φ cất cánh)
        self.spin_ramp = p("spinup_ramp", 1.5).value
        self.land_ramp = p("land_ramp", 1.5).value
        self.kT_scale = p("kT_scale", 1.0).value
        self.pwm_min = p("pwm_min", 1100.0).value
        self.pwm_max = p("pwm_max", 1900.0).value
        self.tilt_abort = math.radians(p("tilt_abort_deg", 60.0).value)
        # SITL + Gazebo đôi khi đứng hình vài trăm ms (lockstep) khi bánh tiếp xúc nhiều;
        # vật lý cũng dừng nên không nguy hiểm. Robot thật có thể đặt nhỏ hơn.
        self.stale_timeout = p("stale_timeout", 1.0).value
        self.log_dir = os.path.expanduser(p("log_dir", "~/AtmoLogs").value)

    # ── trạng thái ──
    def _init_state(self):
        self.fcu = State()
        self.pos = self.vel = None
        self.R = np.eye(3)
        self.omega = np.zeros(3)
        self.phi = None
        self.t_pose = self.t_imu = -1e9
        self.max_gap = 0.0
        self._t_streams = -1e9
        self._phi_sent = None
        self._t_phi_sent = -1e9

    def _init_ros(self, mav):
        sd = qos_profile_sensor_data
        self.create_subscription(State, f"{mav}/state", self.on_state, 10)
        self.create_subscription(PoseStamped, f"{mav}/local_position/pose", self.on_pose, sd)
        self.create_subscription(TwistStamped, f"{mav}/local_position/velocity_local", self.on_vel, sd)
        self.create_subscription(Imu, f"{mav}/imu/data", self.on_imu, sd)
        self.create_subscription(Float64, "phi", self.on_phi, 10)
        self.pub_rc = self.create_publisher(OverrideRCIn, f"{mav}/rc/override", 10)
        self.pub_phi = self.create_publisher(Float64, "phi_ref", 10)
        self.pub_cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.pub_contact = self.create_publisher(Bool, "ground_contact", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_phase = self.create_publisher(String, "mission_phase", latched)
        self.pub_plan = self.create_publisher(Path, "planned_path", latched)
        self.pub_ref = self.create_publisher(PoseStamped, "reference", 10)
        self.cli_arm = self.create_client(CommandBool, f"{mav}/cmd/arming")
        self.cli_mode = self.create_client(SetMode, f"{mav}/set_mode")
        self.cli_cmd = self.create_client(CommandLong, f"{mav}/cmd/command")
        self.cli_iv = self.create_client(MessageInterval, f"{mav}/set_message_interval")

    def _init_mission(self):
        self.phase, self.t_phase = Ph.WAIT, self.now()
        self.u = np.zeros(4)
        self.u_land = 0.0
        self.z_ground = 0.0
        self.traj = self.prof = self.ref = None
        self.t_descent = 0.0
        self.t_touch = None
        self.folded_for_landing = False
        self.yaw_ref = 0.0
        self.att_d = np.zeros(3)
        self.cmd = (0.0, 0.0)
        self.req = None
        self.t_ok = None
        self.abort_reason = ""
        self.t0 = self.now()
        self._n_step = 0
        self.logger = MissionLog(self.log_dir, self.ctrl_name)

    # ═════════════ tiện ích ═════════════
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def goto(self, ph, msg=""):
        self.get_logger().info(f"[{self.phase} → {ph}] {msg}")
        self.phase, self.t_phase = ph, self.now()
        self.pub_phase.publish(String(data=ph))

    def pose_msg(self, x, y, z, yaw=0.0, stamp=None):
        m = PoseStamped()
        m.header.frame_id = "map"
        if stamp is not None:
            m.header.stamp = stamp
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return m

    def publish_plan(self, pts):
        """pts: các điểm (x, y, z[, yaw]) của quỹ đạo dự định → planned_path (RViz)."""
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        path.poses = [self.pose_msg(*p) for p in pts]
        self.pub_plan.publish(path)

    def plan_ground(self):
        """Tích phân lịch tốc độ (v_r, ω_r) từ tham chiếu hiện tại của bộ bám → đường chạy dự định."""
        x, y, yaw = self.tracker.ref
        z = self.z_ground + ground_height(PHI_DRIVE)      # tâm thân khi đứng trên bánh
        pts, dt = [(x, y, z, yaw)], 0.05
        for k in range(int(self.prof.T / dt) + 1):
            v, w = self.prof(k * dt)
            x, y, yaw = x + dt * v * math.cos(yaw), y + dt * v * math.sin(yaw), yaw + dt * w
            if k % 4 == 0:
                pts.append((x, y, z, yaw))
        self.publish_plan(pts)

    def publish_ref(self):
        if self.phase == Ph.FLY and self.ref is not None:
            p, yaw = self.ref.p, self.yaw_ref
        elif self.phase in DRIVE_PHASES:
            p, yaw = [*self.tracker.ref[:2], self.z_ground + ground_height(PHI_DRIVE)], self.tracker.ref[2]
        else:
            return
        self.pub_ref.publish(self.pose_msg(*p, yaw, self.get_clock().now().to_msg()))

    def in_phase(self):
        return self.now() - self.t_phase

    def z_rel(self):
        return float(self.pos[2] - self.z_ground)

    def state(self):
        return XState(self.pos.copy(), self.vel.copy(), self.R.copy(), rot_to_euler(self.R),
                      self.omega.copy(), float(self.phi))

    def call(self, cli, req):
        if not cli.service_is_ready():
            return None
        return cli.call_async(req)

    def send_rc(self, u):
        self.pub_rc.publish(motor_override(u, pwm_min=self.pwm_min, pwm_max=self.pwm_max,
                                           kT_scale=self.kT_scale))

    def release_rc(self):
        self.pub_rc.publish(release_override())

    def force_disarm(self):
        r = CommandLong.Request()
        r.command, r.param1, r.param2 = 400, 0.0, FORCE_DISARM
        self.call(self.cli_cmd, r)

    def set_streams(self):
        """Yêu cầu tần số bản tin; nhắc lại mỗi 1 s vì MAVProxy (nếu có trong chuỗi)
        định kỳ đặt lại stream rate mặc định và xóa mất tần số đã đặt."""
        t = self.now()
        if t - self._t_streams < 1.0 or not self.cli_iv.service_is_ready():
            return
        self._t_streams = t
        for mid, hz in STREAM_RATES:
            r = MessageInterval.Request()
            r.message_id, r.message_rate = mid, hz
            self.cli_iv.call_async(r)

    def phi_cmd(self, phi):
        """Gửi φ_ref khi đổi đích (và nhắc lại mỗi 1 s phòng mất tin)."""
        t = self.now()
        if self._phi_sent != phi or t - self._t_phi_sent > 1.0:
            self.pub_phi.publish(Float64(data=float(phi)))
            self._phi_sent, self._t_phi_sent = phi, t

    def drive_cmd(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.pub_cmd.publish(t)
        self.cmd = (v, w)

    def phi_settled(self, target, tol=0.03, hold=0.5):
        if self.phi is not None and abs(self.phi - target) < tol:
            if self.t_ok is None:
                self.t_ok = self.now()
            return self.now() - self.t_ok > hold
        self.t_ok = None
        return False

    def stale(self):
        t = self.now()
        return t - self.t_pose > self.stale_timeout or t - self.t_imu > self.stale_timeout

    # ── callback ──
    def on_state(self, m):
        self.fcu = m

    def on_pose(self, m):
        t = self.now()
        if self.t_pose > 0:
            self.max_gap = max(self.max_gap, t - self.t_pose)
        q = m.pose.orientation
        self.pos = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
        self.R = quat_to_rot(q.w, q.x, q.y, q.z)
        self.t_pose = t

    def on_vel(self, m):
        self.vel = np.array([m.twist.linear.x, m.twist.linear.y, m.twist.linear.z])

    def on_imu(self, m):
        w = m.angular_velocity
        self.omega = np.array([w.x, w.y, w.z])
        self.t_imu = self.now()

    def on_phi(self, m):
        self.phi = float(m.data)

    # ═════════════ chu kỳ chính ═════════════
    def step(self):
        w = time.perf_counter()
        if self._dbg:
            gap = w - self._w_last
            self._w_last = w
            if gap > 0.05:
                self.get_logger().warn(f"[dbg] chu kỳ trễ {gap:.3f} s (pose {self.now() - self.t_pose:.3f},"
                                       f" imu {self.now() - self.t_imu:.3f})")
        self._step()
        if self._dbg and time.perf_counter() - w > 0.02:
            self.get_logger().warn(f"[dbg] step chạy {time.perf_counter() - w:.3f} s ở pha {self.phase}")

    def _step(self):
        ph = self.phase
        self.set_streams()
        self.pub_contact.publish(Bool(data=ph in GROUND_PHASES or (ph == Ph.SPINUP and not self.airborne())))
        if ph == Ph.WAIT:
            return self.ph_wait()
        if ph not in END_PHASES and self.stale():
            t = self.now()
            return self.abort(f"mất dữ liệu trạng thái: pose trễ {t - self.t_pose:.2f} s, "
                              f"imu trễ {t - self.t_imu:.2f} s")
        if ph in (Ph.FLY, Ph.SPINUP) and max(abs(rot_to_euler(self.R)[:2])) > self.tilt_abort:
            return self.abort("nghiêng quá giới hạn")
        getattr(self, "ph_" + ph.lower())()
        if ph not in END_PHASES:
            self.log()
            self._n_step += 1
            if self._n_step % VIZ_DIVIDER == 0:      # 20 Hz cho RViz
                self.publish_ref()

    def airborne(self):
        return self.pos is not None and self.phi is not None and \
            self.z_rel() > ground_height(self.phi) + 0.03

    # ── pha ──
    def ph_wait(self):
        ready = (self.fcu.connected and self.pos is not None and self.vel is not None
                 and self.phi is not None and not self.stale())
        if not ready:
            if self.in_phase() > 5 and int(self.in_phase()) % 5 == 0:
                self.get_logger().info("chờ MAVROS / trạng thái / phi…", throttle_duration_sec=5.0)
            return
        if self.in_phase() < 3.0:          # cho EKF ổn định
            return
        if abs(self.phi - PHI_DRIVE) > 0.1:
            self.phi_cmd(PHI_DRIVE)
            if not self.phi_settled(PHI_DRIVE, 0.05):
                return
        self.z_ground = self.pos[2] - ground_height(self.phi)
        self.t0 = self.now()
        self.get_logger().info(f"Sẵn sàng: mặt đất z = {self.z_ground:.3f} m, φ = {math.degrees(self.phi):.0f}°")
        if self.drive1_len > 0:
            self.tracker.reset(self.pos[0], self.pos[1], rot_to_euler(self.R)[2])
            self.prof = SpeedProfile(self.drive1_len, self.drive_speed, self.drive_accel)
            self.plan_ground()
            self.goto(Ph.DRIVE1, f"chạy thẳng {self.drive1_len} m")
        else:
            self.goto(Ph.UNFOLD)

    def drive_step(self):
        v_r, w_r = self.prof(self.in_phase())
        yaw = rot_to_euler(self.R)[2]
        v, w = self.tracker.update(self.pos[0], self.pos[1], yaw, v_r, w_r, self.dt,
                                   r_meas=float(self.omega[2]))   # gyro: vòng trong tốc độ quay
        self.drive_cmd(v, w)
        return self.in_phase() > self.prof.T + 1.0

    def ph_drive1(self):
        self.phi_cmd(PHI_DRIVE)
        if self.drive_step():
            self.drive_cmd(0, 0)
            self.t_ok = None
            self.goto(Ph.UNFOLD, f"mở tay về {math.degrees(self.phi_takeoff):.0f}°")

    def ph_unfold(self):
        self.drive_cmd(0, 0)
        self.phi_cmd(self.phi_takeoff)
        if self.phi_settled(self.phi_takeoff):
            self.req = None
            self.goto(Ph.ARM)
        elif self.in_phase() > 15:
            self.abort(f"mở tay không tới {math.degrees(self.phi_takeoff):.0f}° (φ = {math.degrees(self.phi):.0f}°)")

    def ph_arm(self):
        self.u = np.zeros(4)
        self.send_rc(self.u)               # CH13 bật sẵn, motor đứng yên khi vừa arm
        if self.fcu.mode != "GUIDED":
            if self.req is None or self.req.done():
                r = SetMode.Request()
                r.custom_mode = "GUIDED"
                self.req = self.call(self.cli_mode, r)
        elif not self.fcu.armed:
            if self.req is None or self.req.done():
                r = CommandBool.Request()
                r.value = True
                self.req = self.call(self.cli_arm, r)
        else:
            self.ctrl.reset()
            self.goto(Ph.SPINUP, f"tăng lực đẩy đều tới {self.spin_factor:.2f}·u_hover")
        if self.in_phase() > 15:
            self.abort("không chuyển được GUIDED / arm")

    def ph_spinup(self):
        u_h = self.model.config(self.phi).u_hover
        k = min(self.in_phase() / self.spin_ramp, 1.0)
        self.u = np.full(4, min(self.spin_factor * u_h * k, 1.0))
        self.send_rc(self.u)
        if self.airborne():
            self.start_flight()
        elif self.in_phase() > self.spin_ramp + 3.0:
            self.abort("không rời đất")

    def start_flight(self):
        p0 = self.pos.copy()
        top = np.array([p0[0], p0[1], self.z_ground + self.altitude])
        segs = [Quintic(p0, top, self.climb_time), Hold(top, 1.0)]
        if self.path == "eight":
            segs += [Lemniscate(top, self.eight_size, self.eight_size, self.eight_time), Hold(top, 1.0)]
        else:
            segs += [Hold(top, self.hover_time)]
        self.t_descent = sum(s.T for s in segs)
        z_low = self.z_ground + ground_height(self.phi_land) - self.touch_margin
        segs += [Quintic(top, [top[0], top[1], z_low], self.descent_time)]
        self.traj = Sequence(segs)
        self.publish_plan([self.traj(t)[0] for t in np.arange(0.0, self.traj.T, 0.1)])
        self.yaw_ref = rot_to_euler(self.R)[2]
        self.ref = Reference(p0, np.zeros(3), np.zeros(3), self.yaw_ref)
        self.folded_for_landing = False
        self.t_touch = None
        self.ctrl.reset()
        self.ctrl.integrate = True
        self.phi_cmd(0.0)
        self.goto(Ph.FLY, f"rời đất ở u = {self.u.mean():.3f}; mở φ → 0, leo lên {self.altitude} m")

    def ph_fly(self):
        t = self.in_phase()
        pr, vr, ar = self.traj(t)
        self.ref = Reference(pr, vr, ar, self.yaw_ref)
        if t >= self.t_descent and not self.folded_for_landing:
            # Hạ cánh: GIỮ bánh mở (φ = φ_land) tới khi chạm đất, chưa gập.
            self.phi_cmd(self.phi_land)
            self.folded_for_landing = True
            self.get_logger().info(f"hạ độ cao, giữ bánh cho hạ cánh φ → {math.degrees(self.phi_land):.0f}°")
        out = self.ctrl.update(self.state(), self.ref, self.dt)
        self.att_d = out.att_d
        self.u = out.alloc.u
        self.send_rc(self.u)
        if t > self.t_descent + 0.5 * self.descent_time and self.touched_down():
            self.u_land = float(self.u.mean())
            self.ctrl.integrate = False
            self.goto(Ph.LAND, f"chạm đất (v_z = {self.vel[2]:.2f} m/s), giảm lực đẩy đều")
        if t > self.traj.T + 8.0:
            self.abort("không phát hiện chạm đất")

    def touched_down(self) -> bool:
        """Đang hạ, gần mặt đất và vận tốc đứng đã về ~0 trong ít nhất 0,15 s."""
        near = self.z_rel() < ground_height(self.phi) + 0.04
        if near and self.vel[2] > -0.05:
            self.t_touch = self.t_touch or self.now()
        else:
            self.t_touch = None
        return bool((self.t_touch and self.now() - self.t_touch > 0.15)) or \
            self.z_rel() < ground_height(self.phi) + 0.01

    def landing_confirmed(self) -> bool:
        """Đã đáp hẳn: FCU disarm và không còn báo trên không, và đã ở gần mặt đất."""
        st = self.fcu
        in_air = getattr(st, "landed_state", None) in (2, 3, 4)   # IN_AIR/TAKEOFF/LANDING
        if in_air or st.armed:
            return False
        return self.pos is not None and self.z_rel() < ground_height(self.phi) + 0.05

    def ph_land(self):
        k = max(0.0, 1.0 - self.in_phase() / self.land_ramp)
        self.u = np.full(4, self.u_land * k)
        self.send_rc(self.u)
        # Giữ bánh mở trong suốt quá trình hạ cánh.
        self.phi_cmd(self.phi_land)
        if k <= 0.0:
            self.finish_motors()
            self.t_ok = None
            self.goto(Ph.FOLD, "đã hạ cánh + disarm, gập bánh về trạng thái xe")

    def finish_motors(self):
        for _ in range(3):
            self.send_rc(np.zeros(4))
        self.release_rc()
        self.force_disarm()

    def ph_fold(self):
        if not self.landing_confirmed():
            return                      # chờ đáp hẳn rồi mới gập (an toàn)
        self.phi_cmd(PHI_DRIVE)
        if self.phi_settled(PHI_DRIVE):
            if self.circle_r > 0:
                self.tracker.reset(self.pos[0], self.pos[1], rot_to_euler(self.R)[2])
                L = 2 * math.pi * abs(self.circle_r) * self.circle_laps
                self.prof = SpeedProfile(L, self.drive_speed, self.drive_accel, self.circle_r)
                self.plan_ground()
                self.goto(Ph.DRIVE2, f"chạy vòng tròn R = {self.circle_r} m")
            else:
                self.goto(Ph.DONE)
        elif self.in_phase() > 15:
            self.get_logger().warn(f"gập chưa tới 90° (φ = {math.degrees(self.phi):.0f}°), dừng")
            self.goto(Ph.DONE)

    def ph_drive2(self):
        if self.drive_step():
            self.drive_cmd(0, 0)
            self.goto(Ph.DONE, "xong nhiệm vụ")

    def ph_done(self):
        self.drive_cmd(0, 0)

    def ph_abort(self):
        pass

    def abort(self, reason):
        self.abort_reason = reason
        self.get_logger().error(f"ABORT ở pha {self.phase}: {reason}")
        if self.phase == Ph.FLY and self.fcu.armed:
            # trả quyền cho ArduPilot và để nó tự hạ cánh
            self.release_rc()
            r = SetMode.Request()
            r.custom_mode = "LAND"
            self.call(self.cli_mode, r)
        elif self.phase in MOTOR_PHASES:
            self.finish_motors()
        self.drive_cmd(0, 0)
        self.goto(Ph.ABORT)

    # ═════════════ log ═════════════
    def log(self):
        if self.pos is None or self.vel is None or self.phi is None:
            return
        ref = self.ref.p if (self.ref is not None and self.phase == Ph.FLY) else [math.nan] * 3
        tr = self.tracker.ref if self.phase in DRIVE_PHASES else [math.nan] * 3
        self.logger.append(self.now() - self.t0, self.phase, self.pos, self.vel, ref,
                           rot_to_euler(self.R), self.att_d, self.omega, self.phi,
                           self.u, self.cmd, tr)

    def save(self):
        self.logger.z_ground = self.z_ground
        self.logger.abort_reason = self.abort_reason
        self.logger.max_gap = self.max_gap
        d = self.logger.save()
        if d:
            self.get_logger().info(f"Đã lưu log: {d} (khoảng hở pose dài nhất {self.max_gap:.2f} s)")


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = AtmoMission()
    try:
        while rclpy.ok() and node.phase not in END_PHASES:
            rclpy.spin_once(node, timeout_sec=0.1)
        t_end = time.time() + 1.0
        while rclpy.ok() and time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        if rclpy.ok() and node.phase in MOTOR_PHASES:
            node.get_logger().warn("Bị dừng giữa chừng: trả quyền motor cho ArduPilot")
            if node.phase == Ph.FLY:
                node.abort("người dùng dừng")
            else:
                node.finish_motors()
            for _ in range(5):
                rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
