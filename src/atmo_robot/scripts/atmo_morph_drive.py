#!/usr/bin/env python3
"""Lớp điều khiển biến hình và chạy đất cho robot bay–chạy (atmo).

Vào (trong namespace robot, mặc định /atmo):
  phi_ref      std_msgs/Float64      góc gập mong muốn φ_ref (rad), 0 bay … π/2 chạy
  cmd_vel      geometry_msgs/Twist   linear.x (m/s), angular.z (rad/s) khi chạy đất
  joint_states sensor_msgs/JointState  (từ Gazebo qua bridge)
  ground_contact std_msgs/Bool       (tùy chọn) bộ điều khiển báo đang chạm đất; có tin
                                     trong 1 s gần nhất thì dùng thay cho trạng thái FCU
Ra:
  fold_left_cmd, fold_right_cmd    std_msgs/Float64  góc servo (rad)
  wheel_left_cmd, wheel_right_cmd  std_msgs/Float64  tốc độ bánh (rad/s)
  phi                              std_msgs/Float64  φ đo được (trung bình 2 tay)

Góc gập đi theo đa thức bậc 5 với thời gian T = max(T_min, 1,875·|Δφ|/φ̇_max) để
tốc độ lớn nhất không vượt φ̇_max (tài liệu mục 2.4). Tốc độ bánh theo mô hình xe
vi sai có vệt bánh phụ thuộc φ (mục 3.8):
  l_b(φ) = a + (b + R_w)·cos φ,  ω_L,R = (v ∓ r·χ·l_b) / R_w
χ (track_scale) giãn vết bánh để bù trượt ngang khi rẽ kiểu skid-steer (báo cáo 4.1.12).

Gập khi đứng trên bánh (tham số ground_fold_assist):
  Đổi φ buộc điểm chạm trượt ngang. Với μ = 0,5 và bánh đứng yên, ma sát tĩnh hãm
  cơ cấu ở ~45° (thử trên Gazebo: tăng servo lên 20 N·m hay đỡ ~100 % trọng lượng
  bằng lực đẩy đều không gỡ được). Lăn bánh tới–lui ±dither_speed thì gập trơn
  tru, robot chỉ xê dịch vài cm.
    roll   (mặc định) lăn bánh tới–lui trong lúc gập
    thrust GUIDED + arm, giữ thân ngang và đỡ phần trọng lượng assist_fraction bằng
           lực đẩy (cần MAVROS, GUID_OPTIONS = 8); gập xong tắt lực đẩy, disarm
    both   cả hai
    none   không hỗ trợ

Cấu trúc: FoldTrajectory là quỹ đạo gập (thuần toán, không phụ thuộc ROS);
ThrustAssist là máy trạng thái lực đẩy đỡ (idle → arming → spool → spinup → fold →
spindown); MorphDrive nối ROS, bánh xe và hai phần trên.
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Float64

try:
    from mavros_msgs.msg import AttitudeTarget, ExtendedState, State
    from mavros_msgs.srv import CommandBool, CommandLong, SetMode, StreamRate
    HAVE_MAVROS = True
except ImportError:  # chạy được không cần MAVROS, chỉ mất chế độ lực đẩy
    HAVE_MAVROS = False

ON_GROUND = 1        # mavros_msgs/ExtendedState.LANDED_STATE_ON_GROUND
IN_AIR = 2           # mavros_msgs/ExtendedState.LANDED_STATE_IN_AIR
TAKEOFF = 3          # mavros_msgs/ExtendedState.LANDED_STATE_TAKEOFF
LANDING = 4          # mavros_msgs/ExtendedState.LANDED_STATE_LANDING
IN_AIR_STATES = (IN_AIR, TAKEOFF, LANDING)
FORCE_DISARM = 21196.0
FOLD_TOL = 1e-3      # rad, coi hai đích φ là như nhau
G = 9.81


def quintic(s: float) -> float:
    """Đa thức bậc 5 nối 0→1 với vận tốc, gia tốc bằng 0 ở hai đầu (s ∈ [0, 1])."""
    return 10 * s**3 - 15 * s**4 + 6 * s**5


class FoldTrajectory:
    """Quỹ đạo gập φ: đoạn (φ đầu, φ cuối, t0, T) theo đa thức bậc 5."""

    def __init__(self, phi0: float, phidot_max: float, T_min: float = 0.5, hold: bool = True):
        self.phidot_max, self.T_min = phidot_max, T_min
        self.hold = hold
        self.seg = (phi0, phi0, -1e9, 1.0)

    def __call__(self, t: float) -> float:
        p0, p1, t0, T = self.seg
        s = min(max((t - t0) / T, 0.0), 1.0)
        phi = p0 + (p1 - p0) * quintic(s)
        if s >= 1.0 and (self.hold or p1 > p0):   # giữ ở đích khi gập hoặc khi hold
            return p1
        return phi

    def start(self, goal: float, t: float, phi_meas: float | None, folding: bool) -> float:
        start = self(t)
        if phi_meas is not None and not folding:
            start = phi_meas          # bắt đầu từ góc thật (có thể đang kẹt)
        T = max(self.T_min, 1.875 * abs(goal - start) / self.phidot_max)
        self.seg = (start, goal, t, T)
        return T

    def folding(self, t: float, phi_meas: float | None, settle_tol: float,
                settle_timeout: float) -> bool:
        """Đang gập: trong quỹ đạo, hoặc φ đo chưa tới đích (tay chậm hơn quỹ đạo
        khi ma sát cản), tối đa settle_timeout giây sau khi quỹ đạo kết thúc."""
        _, p1, t0, T = self.seg
        if t < t0:
            return False
        if t <= t0 + T + 0.5:
            return True
        lag = phi_meas is not None and abs(phi_meas - p1) > settle_tol
        return lag and t <= t0 + T + settle_timeout

    @property
    def goal(self) -> float:
        return self.seg[1]

    @property
    def t0(self) -> float:
        return self.seg[2]


class ThrustAssist:
    """Máy trạng thái đỡ trọng lượng bằng lực đẩy đều khi gập trên mặt đất.

    idle → arming (GUIDED + arm) → spool (chờ motor quay) → spinup (tăng lực)
    → fold (giữ lực trong lúc gập) → spindown (giảm lực, disarm nếu trước đó không arm).
    Trả về lực đẩy chuẩn hóa u ∈ [0, 1] cho mỗi bước.
    """

    def __init__(self, mg: float, kT: float, k_assist: float, u_max: float,
                 T_ramp: float, T_spool: float):
        self.mg, self.kT = mg, kT
        self.k_assist, self.u_max = k_assist, u_max
        self.T_ramp, self.T_spool = T_ramp, T_spool
        self.mode = "idle"
        self.t_mode = 0.0
        self.t_retry = 0.0
        self.goal = None
        self.was_armed = False

    def hold_u(self, phi_c: float) -> float:
        return min(self.u_max, self.k_assist * self.mg / (4 * self.kT * max(math.cos(phi_c), 0.05)))

    def step(self, t: float, phi_c: float, fcu_state, fold_done, on_start_fold, arm,
             ground_ok=None) -> float:
        """Một bước; arm(on) phát lệnh arm/disarm, fold_done() → còn đang gập hay không,
        on_start_fold(goal, t) mở quỹ đạo gập mới, ground_ok() → còn trên đất (an toàn)."""
        dt = t - self.t_mode
        u_hold = self.hold_u(phi_c)
        st = fcu_state
        if (self.mode in ("arming", "spool", "spinup", "fold", "spindown")
                and ground_ok is not None and not ground_ok()):
            # Rời đất giữa chừng: hủy đỡ lực đẩy, không gập tiếp khi còn trên không.
            self.set_mode("idle", t)
            if not self.was_armed:
                arm(False)
            return 0.0
        if self.mode == "arming" and not fold_done():
            # fold_done() false = đích đã đạt (không còn gập) → người dùng hủy/kẹt
            self.set_mode("idle", t)
            if not self.was_armed:
                arm(False)
            return 0.0
        if self.mode == "arming":
            if st and st.armed and st.mode == "GUIDED":
                self.set_mode("spool", t)
            elif dt > 8.0:
                self.set_mode("idle", t)
                on_start_fold(self.goal, t)
            elif t - self.t_retry > 1.0:
                self.t_retry = t
                arm(True)
            return 0.0
        if self.mode == "spool":                    # chờ ArduPilot cho motor quay hẳn
            if dt >= self.T_spool:
                self.set_mode("spinup", t)
            return 0.0
        if self.mode == "spinup":
            if dt >= self.T_ramp:
                on_start_fold(self.goal, t)
                self.set_mode("fold", t)
            return u_hold * min(dt / self.T_ramp, 1.0)
        if self.mode == "fold":
            if not fold_done():
                self.set_mode("spindown", t)
            return u_hold
        if self.mode == "spindown":
            if dt >= self.T_ramp:
                if not self.was_armed:
                    arm(False)
                self.set_mode("idle", t)
                return 0.0
            return u_hold * (1 - dt / self.T_ramp)
        return 0.0

    def set_mode(self, mode: str, t: float):
        self.mode, self.t_mode = mode, t


class MorphDrive(Node):
    def __init__(self):
        super().__init__("atmo_morph_drive")
        p = self.declare_parameter
        self._geometry(p)
        self._wal_speed(p)
        self._assist_params(p)
        mav = p("mavros_ns", "/mavros").value.rstrip("/")

        self.phi_meas = None
        phi0 = p("phi_initial", 0.0).value
        # Gập: servo chủ động, giữ ở đích. Mở: bị động (lò xo/trọng lực), chỉ phát đích
        # rồi về 0 để không giữ tay khi robot đã bay (tránh kẹt khớp).
        self.fold = FoldTrajectory(phi0, self.phidot_max, self.T_min)
        self.unfold = FoldTrajectory(phi0, self.phidot_max, self.T_min, hold=False)
        self.traj = self.fold
        self.allow_fold = False
        self.twist = Twist()
        self.t_twist = -1e9
        self.contact = None
        self.t_contact = -1e9
        self.fcu_state = None
        self.landed = None
        self.yaw = 0.0

        self._init_publishers()
        self._init_mavros(mav)
        self.assist = ThrustAssist(self.mg, self.kT, self.k_assist, self.u_max,
                                   self.T_ramp, self.T_spool)
        self.create_timer(1.0 / self.rate, self.step)

    # ── tham số ──
    def _geometry(self, p):
        self.a = p("a", 0.100).value
        self.b = p("b", 0.090).value
        self.Rw = p("Rw", 0.090).value
        self.phidot_max = p("phidot_max", math.pi / 4).value
        self.T_min = p("T_min", 0.5).value
        self.track_scale = p("track_scale", 3.2).value       # χ (Gazebo đo được 3,2)

    def _wal_speed(self, p):
        self.w_max = p("wheel_speed_max", 16.6).value      # rad/s ở bánh
        self.min_drive_phi = p("min_drive_phi", 1.0).value  # rad, dưới mức này không chạy bánh
        self.cmd_timeout = p("cmd_vel_timeout", 0.5).value
        self.rate = p("rate", 50.0).value

    def _assist_params(self, p):
        assist = p("ground_fold_assist", "roll").value
        self.use_roll = assist in ("roll", "both")
        self.use_thrust = assist in ("thrust", "both")
        self.dither_speed = p("dither_speed", 4.0).value    # rad/s ở bánh
        self.dither_freq = p("dither_freq", 2.0).value      # Hz
        self.settle_tol = p("settle_tol", 0.03).value       # rad
        self.settle_timeout = p("settle_timeout", 6.0).value  # s
        self.mg = p("mass", 2.022).value * G
        self.kT = p("kT", 13.0).value
        self.k_assist = p("assist_fraction", 0.6).value     # phần trọng lượng được đỡ
        self.u_max = p("assist_thrust_max", 0.7).value
        self.T_ramp = p("assist_ramp", 1.0).value
        self.T_spool = p("assist_spool_wait", 2.0).value    # chờ motor quay sau khi arm

    # ── ROS ──
    def _init_publishers(self):
        self.pub_fl = self.create_publisher(Float64, "fold_left_cmd", 10)
        self.pub_fr = self.create_publisher(Float64, "fold_right_cmd", 10)
        self.pub_wl = self.create_publisher(Float64, "wheel_left_cmd", 10)
        self.pub_wr = self.create_publisher(Float64, "wheel_right_cmd", 10)
        self.pub_phi = self.create_publisher(Float64, "phi", 10)
        self.pub_grounded = self.create_publisher(Bool, "morph_grounded", 10)
        self.create_subscription(Float64, "phi_ref", self.on_phi_ref, 10)
        self.create_subscription(Twist, "cmd_vel", self.on_twist, 10)
        self.create_subscription(JointState, "joint_states", self.on_js, 10)
        self.create_subscription(Bool, "ground_contact", self.on_contact, 10)

    def _init_mavros(self, mav):
        self.have_mavros = HAVE_MAVROS
        if not HAVE_MAVROS:
            if self.use_thrust:
                self.get_logger().warn("Không có mavros_msgs: bỏ chế độ gập có lực đẩy")
                self.use_thrust = False
            return
        self.create_subscription(State, f"{mav}/state", self.on_state, 10)
        self.create_subscription(ExtendedState, f"{mav}/extended_state", self.on_ext, 10)
        self.create_subscription(Imu, f"{mav}/imu/data", self.on_imu, qos_profile_sensor_data)
        self.pub_att = self.create_publisher(AttitudeTarget, f"{mav}/setpoint_raw/attitude", 10)
        self.cli_arm = self.create_client(CommandBool, f"{mav}/cmd/arming")
        self.cli_cmd = self.create_client(CommandLong, f"{mav}/cmd/command")
        self.cli_mode = self.create_client(SetMode, f"{mav}/set_mode")
        # ArduPilot chỉ gửi ATTITUDE/IMU/EXTENDED_SYS_STATE khi được yêu cầu luồng
        self.cli_rate = self.create_client(StreamRate, f"{mav}/set_stream_rate")
        self.rate_done = False
        self.create_timer(2.0, self.request_streams)

    # ── tiện ích ──
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def folding(self, t):
        return self.traj.folding(t, self.phi_meas, self.settle_tol, self.settle_timeout)

    def start_fold(self, goal, t):
        """Gập (goal > φ hiện tại) = servo chủ động; mở = bị động."""
        folding = self.folding(t)
        current = self.traj(t) if folding else self.phi_meas
        if current is None:                 # chưa có φ đo: suy từ đích đang giữ
            current = self.traj.goal if self.traj is self.fold else 0.0
        prev = self.traj
        self.traj = self.fold if goal > current else self.unfold
        T = self.traj.start(goal, t, self.phi_meas, folding and self.traj is prev)
        self.get_logger().info(f"{'gập' if self.traj is self.fold else 'mở'} "
                               f"{math.degrees(self.traj.seg[0]):.0f}° → "
                               f"{math.degrees(goal):.0f}° trong {T:.1f} s")

    def on_contact(self, msg):
        self.contact = msg.data
        self.t_contact = self.now()

    def on_ground(self):
        """Đang đứng trên đất. Ưu tiên tin ground_contact của bộ điều khiển (khi ROS
        cầm quyền motor, ArduPilot luôn tưởng đang ở đất). Không có thì: FCU disarm
        hoặc báo ON_GROUND; không có thông tin FCU thì coi là ở đất."""
        if self.contact is not None and self.now() - self.t_contact < 1.0:
            return self.contact
        st = self.fcu_state
        if st is None or not st.connected:
            return True
        return (not st.armed) or self.landed == ON_GROUND

    def confirmed_ground(self):
        """Đã đáp hẳn: không có tín hiệu nào báo còn trên không.

        Khác on_ground (dùng cho gập có đỡ), đây là điều kiện an toàn để gập bánh
        *sau khi hạ cánh*: nếu FCU báo IN_AIR/TAKEOFF/LANDING thì KHÔNG coi là đất,
        kể cả khi ground_contact (từ bộ điều khiển) nói đã chạm."""
        st = self.fcu_state
        if st is not None and st.connected and self.landed in IN_AIR_STATES:
            return False
        return self.on_ground()

    def request_streams(self):
        if self.rate_done or not self.cli_rate.service_is_ready():
            return
        if self.fcu_state is None or not self.fcu_state.connected:
            return
        self.cli_rate.call_async(StreamRate.Request(stream_id=0, message_rate=20, on_off=True))
        self.rate_done = True

    def arm(self, on):
        if on:
            self.cli_mode.call_async(SetMode.Request(custom_mode="GUIDED"))
            self.cli_arm.call_async(CommandBool.Request(value=True))
        else:  # ArduPilot từ chối disarm thường khi chưa nhận ra đã tiếp đất
            self.cli_cmd.call_async(CommandLong.Request(command=400, param1=0.0, param2=FORCE_DISARM))

    # ── callback ──
    def on_phi_ref(self, msg):
        goal = min(max(msg.data, 0.0), math.pi / 2)
        t = self.now()
        cur = self.traj(t) if self.folding(t) else self.phi_meas
        if goal > 0.05 and not self.confirmed_ground() and (
                cur is None or goal > cur + 0.03):
            # Không gập khi còn trên không (chưa đáp): chỉ gập sau khi robot đã ở đất.
            self.allow_fold = False
            if self.assist.mode == "idle":
                self.get_logger().warn(
                    "Bỏ qua lệnh gập: robot chưa đáp đất (landed_state còn trên không)",
                    throttle_duration_sec=2.0)
            return
        self.allow_fold = True
        if abs(goal - self.traj.goal) < FOLD_TOL and self.assist.mode == "idle":
            return          # cùng đích: không bắt đầu lại quỹ đạo (cho phép phát lặp)
        if self.assist.mode != "idle":                 # đang có lực đẩy: chỉ đổi đích
            self.assist.goal = goal
            if self.assist.mode in ("fold", "spindown"):
                self.start_fold(goal, t)
                self.assist.set_mode("fold", t)
            return
        if (self.use_thrust and self.confirmed_ground() and self.fcu_state is not None
                and self.fcu_state.connected and abs(goal - self.traj(t)) > 0.03):
            self.assist.goal = goal
            self.assist.was_armed = self.fcu_state.armed
            self.get_logger().info("Ở mặt đất: GUIDED + arm để đỡ lực đẩy khi gập")
            if not self.assist.was_armed:
                self.arm(True)
            self.assist.t_retry = t
            self.assist.set_mode("arming", t)
            return
        self.start_fold(goal, t)

    def on_twist(self, msg):
        self.twist, self.t_twist = msg, self.now()

    def on_js(self, msg):
        q = dict(zip(msg.name, msg.position))
        if "fold_left_joint" in q and "fold_right_joint" in q:
            self.phi_meas = 0.5 * (q["fold_left_joint"] + q["fold_right_joint"])

    def on_state(self, msg):
        self.fcu_state = msg

    def on_ext(self, msg):
        self.landed = msg.landed_state

    def on_imu(self, msg):
        q = msg.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))

    # ── lực đẩy đỡ ──
    def thrust_step(self, t, phi_c):
        """Cập nhật máy trạng thái lực đẩy, trả về lực đẩy chuẩn hóa."""
        prev = self.assist.mode
        u = self.assist.step(t, phi_c, self.fcu_state, lambda: self.folding(t),
                             self.start_fold, self.arm, self.confirmed_ground)
        if prev == "arming" and self.assist.mode == "idle":
            self.get_logger().error("Không arm/GUIDED được: gập không có lực đẩy")
        elif prev == "spindown" and self.assist.mode == "idle":
            self.get_logger().info("Gập xong, tắt lực đẩy đỡ")
        return u

    def send_attitude(self, u):
        msg = AttitudeTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.type_mask = (AttitudeTarget.IGNORE_ROLL_RATE | AttitudeTarget.IGNORE_PITCH_RATE
                         | AttitudeTarget.IGNORE_YAW_RATE)
        msg.orientation.z = math.sin(self.yaw / 2)   # nằm ngang, giữ hướng hiện tại
        msg.orientation.w = math.cos(self.yaw / 2)
        msg.thrust = float(min(max(u, 0.0), 1.0))
        self.pub_att.publish(msg)

    # ── vòng chính ──
    def step(self):
        t = self.now()
        if self.assist.mode != "idle":
            u = self.thrust_step(t, self.traj(t))
            if self.assist.mode != "idle":
                self.send_attitude(u)
        phi_c = self.traj(t)
        self.pub_fl.publish(Float64(data=phi_c))
        self.pub_fr.publish(Float64(data=phi_c))
        phi = self.phi_meas if self.phi_meas is not None else phi_c
        self.pub_phi.publish(Float64(data=phi))
        self.pub_grounded.publish(Bool(data=self.confirmed_ground()))

        # Đang gập trên đất: lăn tới–lui để gỡ ma sát tĩnh ngang ở điểm chạm
        if self.use_roll and self.folding(t) and self.on_ground():
            w = self.dither_speed * math.sin(2 * math.pi * self.dither_freq * (t - self.traj.t0))
            self.pub_wl.publish(Float64(data=w))
            self.pub_wr.publish(Float64(data=w))
            return
        self.drive(phi)

    def drive(self, phi: float):
        """Vận tốc bánh theo mô hình vi sai (bị chặn bởi w_max), từ cmd_vel gần nhất."""
        v, r = self.twist.linear.x, self.twist.angular.z
        t = self.now()
        if t - self.t_twist > self.cmd_timeout or self.assist.mode != "idle" or self.folding(t):
            v = r = 0.0
        if phi < self.min_drive_phi and (v or r):
            self.get_logger().warn(
                f"φ = {math.degrees(phi):.0f}° < {math.degrees(self.min_drive_phi):.0f}°:"
                " bánh chưa chạm đất đúng tư thế, bỏ qua cmd_vel", throttle_duration_sec=2.0)
            v = r = 0.0
        lb = self.a + (self.b + self.Rw) * math.cos(phi)
        wl = (v - r * self.track_scale * lb) / self.Rw
        wr = (v + r * self.track_scale * lb) / self.Rw
        k = max(1.0, abs(wl) / self.w_max, abs(wr) / self.w_max)
        self.pub_wl.publish(Float64(data=wl / k))
        self.pub_wr.publish(Float64(data=wr / k))


def main():
    rclpy.init()
    node = MorphDrive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
