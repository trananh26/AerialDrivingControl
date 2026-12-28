#!/usr/bin/env python3
"""Node hiển thị cho RViz: robot, đường đi thực, quỹ đạo dự định, tham chiếu, pha.

    ros2 launch atmo_control rviz.launch.py     (thường mở cùng sim_mission.launch.py)

Mọi thứ vẽ trong hệ "map" của MAVROS (ENU, gốc tại điểm EKF khởi động) — cùng hệ
với tham chiếu của bộ điều khiển, nên sai số bám nhìn thấy đúng như bộ điều khiển thấy.

Vào:  /mavros/local_position/pose          → TF map → base_link, đường đi thực
      /atmo/planned_path  (từ atmo_mission) → vẽ lại nguyên trạng
      /atmo/reference, /atmo/mission_phase, /atmo/phi
Ra:   /tf (map → base_link), /atmo/viz/actual_path, /atmo/viz/markers
Phần còn lại của robot (tay gập, bánh, cánh) do robot_state_publisher dựng từ URDF.
joint_states của Gazebo mang tem thời gian mô phỏng, còn pose MAVROS mang tem thời gian
thực → RViz không ghép được chuỗi TF (hai mốc cách nhau hàng chục năm). Node này đóng
lại tem bằng giờ thực để khớp MAVROS:
      /atmo/joint_states → /atmo/viz/joint_states → robot_state_publisher
Chữ trên RViz không dấu: font của RViz chỉ có ký tự ASCII.
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA, Float64, String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

PHASE_TEXT = {      # không dấu: font của RViz chỉ có ASCII
    "WAIT": "CHO SAN SANG", "DRIVE1": "CHAY DAT (thang)", "UNFOLD": "MO TAY", "ARM": "ARM",
    "SPINUP": "TANG LUC DAY", "FLY": "BAY", "LAND": "DAP", "FOLD": "GAP TAY",
    "DRIVE2": "CHAY DAT (vong tron)", "DONE": "XONG", "ABORT": "ABORT",
}


class AtmoViz(Node):
    def __init__(self):
        super().__init__("atmo_viz")
        p = self.declare_parameter
        mav = p("mavros_ns", "/mavros").value.rstrip("/")
        ns = p("robot_ns", "/atmo").value.rstrip("/")
        self.frame = p("frame", "map").value
        self.min_step = p("path_min_step", 0.01).value       # m giữa 2 điểm đường đi
        self.max_pts = int(p("path_max_points", 20000).value)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tfb = TransformBroadcaster(self)
        self.pub_path = self.create_publisher(Path, f"{ns}/viz/actual_path", 10)
        self.pub_mk = self.create_publisher(MarkerArray, f"{ns}/viz/markers", 10)
        self.create_subscription(PoseStamped, f"{mav}/local_position/pose", self.on_pose,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, f"{ns}/reference", self.on_ref, 10)
        self.create_subscription(String, f"{ns}/mission_phase", self.on_phase, latched)
        self.create_subscription(Float64, f"{ns}/phi", self.on_phi, 10)
        self.pub_js = self.create_publisher(JointState, f"{ns}/viz/joint_states", 10)
        self.create_subscription(JointState, f"{ns}/viz/joint_states_sim", self.on_joints, 10)

        self.path = Path()
        self.path.header.frame_id = self.frame
        self.pose = None
        self.ref = None
        self.phase = "—"
        self.phi = None
        self.create_timer(0.2, self.publish)

    def on_pose(self, m: PoseStamped):
        self.pose = m
        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = self.frame
        t.child_frame_id = "base_link"
        t.transform.translation.x = m.pose.position.x
        t.transform.translation.y = m.pose.position.y
        t.transform.translation.z = m.pose.position.z
        t.transform.rotation = m.pose.orientation
        self.tfb.sendTransform(t)
        last = self.path.poses[-1].pose.position if self.path.poses else None
        q = m.pose.position
        if last is None or math.dist((q.x, q.y, q.z), (last.x, last.y, last.z)) > self.min_step:
            m.header.frame_id = self.frame
            self.path.poses.append(m)
            del self.path.poses[:-self.max_pts]

    def stamp(self):
        """Tem thời gian hiện hành: giờ mô phỏng nếu use_sim_time (cùng nguồn với
        /atmo/joint_states của Gazebo), ngược lại giờ thực."""
        return self.get_clock().now().to_msg()

    def on_joints(self, m: JointState):
        m.header.stamp = self.stamp()
        self.pub_js.publish(m)

    def on_ref(self, m):
        self.ref = m

    def on_phase(self, m):
        if m.data == "DRIVE1" or (m.data != self.phase and self.phase in ("DONE", "ABORT")):
            self.path.poses.clear()            # nhiệm vụ mới: xóa đường đi cũ
        self.phase = m.data

    def on_phi(self, m):
        self.phi = m.data

    def marker(self, mid, mtype, color, scale):
        mk = Marker()
        mk.header.frame_id = self.frame
        mk.header.stamp = self.stamp()
        mk.ns, mk.id, mk.type, mk.action = "atmo", mid, mtype, Marker.ADD
        mk.color = ColorRGBA(r=float(color[0]), g=float(color[1]), b=float(color[2]), a=float(color[3]))
        mk.scale.x = mk.scale.y = mk.scale.z = scale
        mk.pose.orientation.w = 1.0
        return mk

    def publish(self):
        self.path.header.stamp = self.stamp()
        self.pub_path.publish(self.path)
        arr = MarkerArray()
        if self.ref is not None and self.phase in ("DRIVE1", "FLY", "DRIVE2"):
            mk = self.marker(0, Marker.SPHERE, (1.0, 0.85, 0.1, 0.9), 0.06)
            mk.pose.position = self.ref.pose.position
            arr.markers.append(mk)
            if self.pose is not None:
                ln = self.marker(1, Marker.LINE_LIST, (1.0, 0.85, 0.1, 0.9), 0.008)
                ln.points = [self.pose.pose.position, self.ref.pose.position]
                arr.markers.append(ln)
        else:
            for i in (0, 1):
                mk = self.marker(i, Marker.SPHERE, (0, 0, 0, 0), 0.01)
                mk.action = Marker.DELETE
                arr.markers.append(mk)
        if self.pose is not None:
            mk = self.marker(2, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0), 0.12)
            mk.pose.position.x = self.pose.pose.position.x
            mk.pose.position.y = self.pose.pose.position.y
            mk.pose.position.z = self.pose.pose.position.z + 0.45
            txt = PHASE_TEXT.get(self.phase, self.phase)
            if self.phi is not None:
                txt += f"   phi = {math.degrees(self.phi):.0f} do"
            txt += f"   z = {self.pose.pose.position.z:.2f} m"
            if self.ref is not None and self.phase in ("DRIVE1", "FLY", "DRIVE2"):
                a, b = self.pose.pose.position, self.ref.pose.position
                txt += f"\nsai so {1000 * math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)):.0f} mm"
            mk.text = txt
            if self.phase == "ABORT":
                mk.color = ColorRGBA(r=1.0, g=0.3, b=0.3, a=1.0)
            arr.markers.append(mk)
        self.pub_mk.publish(arr)


def main():
    rclpy.init()
    node = AtmoViz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
