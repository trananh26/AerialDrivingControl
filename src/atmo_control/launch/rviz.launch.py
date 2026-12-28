"""RViz cho robot bay–chạy khi chạy mô phỏng (hoặc robot thật có MAVROS).

    ros2 launch atmo_control rviz.launch.py

Mở sau (hoặc cùng) mô phỏng; sim_mission.launch.py tự mở launch này khi rviz:=true.
Vẽ trong hệ "map" của MAVROS: robot (SDF từ /atmo/robot_description, như x500),
đường đi thực (xanh dương), quỹ đạo dự định (xanh lá), điểm tham chiếu (vàng), pha / φ.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    urdf = (Path(get_package_share_directory("atmo_robot")) / "urdf" / "atmo.urdf").read_text()
    rviz_cfg = str(Path(get_package_share_directory("atmo_control")) / "rviz" / "atmo_sim.rviz")
    # Để RViz (sdformat_urdf) resolve được model://atmo_base khi parse SDF, giống
    # cách robot.launch.py của x500 đặt SDF_PATH từ GZ_SIM_RESOURCE_PATH.
    if "GZ_SIM_RESOURCE_PATH" in os.environ:
        gz_path = os.environ["GZ_SIM_RESOURCE_PATH"]
        os.environ["SDF_PATH"] = (
            os.environ["SDF_PATH"] + ":" + gz_path if "SDF_PATH" in os.environ else gz_path)
    return LaunchDescription([
        DeclareLaunchArgument("rviz_config", default_value=rviz_cfg),
        # Cùng một nguồn thời gian cho cả cây TF: MAVROS phát map→base_link bằng giờ
        # thực, nên RSP ở đây nhận joint_states đã đóng lại tem giờ thực từ atmo_viz
        # (/atmo/viz/joint_states), KHÔNG dùng use_sim_time (joint_states của Gazebo là
        # giờ mô phỏng; trộn hai nguồn thì RViz báo "No transform from [arm_left]").
        # RobotModel của RViz đọc SDF ở /atmo/robot_description (do RSP mô phỏng phát).
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace="atmo/viz", parameters=[{"robot_description": urdf}],
             remappings=[("joint_states", "/atmo/viz/joint_states")]),
        # atmo_viz: đóng lại tem /atmo/joint_states bằng giờ thực, phát map→base_link.
        # (remap dùng tên tuyệt đối vì node subscribe /atmo/viz/joint_states_sim)
        Node(package="atmo_control", executable="atmo_viz", output="screen",
             remappings=[("/atmo/viz/joint_states_sim", "/atmo/joint_states")]),
        Node(package="rviz2", executable="rviz2", name="atmo_rviz",
             arguments=["-d", LaunchConfiguration("rviz_config")]),
    ])
