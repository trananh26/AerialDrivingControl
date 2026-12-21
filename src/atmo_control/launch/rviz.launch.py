"""RViz cho robot bay–chạy khi chạy mô phỏng (hoặc robot thật có MAVROS).

    ros2 launch atmo_control rviz.launch.py

Mở sau (hoặc cùng) mô phỏng; sim_mission.launch.py tự mở launch này khi rviz:=true.
Vẽ trong hệ "map" của MAVROS: robot (URDF + góc gập, bánh), đường đi thực (xanh dương),
quỹ đạo dự định của pha hiện tại (xanh lá), điểm tham chiếu (vàng), pha / φ / sai số.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    urdf = (Path(get_package_share_directory("atmo_robot")) / "urdf" / "atmo.urdf").read_text()
    rviz_cfg = str(Path(get_package_share_directory("atmo_control")) / "rviz" / "atmo_sim.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("rviz_config", default_value=rviz_cfg),
        DeclareLaunchArgument("joint_rate", default_value="30.0",
                              description="Hz: giảm /atmo/joint_states (Gazebo phát 1 kHz) cho RViz."),
        # Gazebo phát joint_states 1 kHz → giảm còn 30 Hz trước khi dựng TF cho RViz
        Node(package="topic_tools", executable="throttle", name="joint_throttle", namespace="atmo/viz",
             arguments=["messages", "/atmo/joint_states", LaunchConfiguration("joint_rate"),
                        "/atmo/viz/joint_states_sim"]),
        # base_link → tay, bánh, cánh theo URDF, từ /atmo/viz/joint_states (atmo_viz đóng lại
        # tem thời gian thực); frame map → base_link do atmo_viz phát
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             namespace="atmo/viz", parameters=[{"robot_description": urdf}]),
        Node(package="atmo_control", executable="atmo_viz", output="screen"),
        Node(package="rviz2", executable="rviz2", name="atmo_rviz",
             arguments=["-d", LaunchConfiguration("rviz_config")]),
    ])
