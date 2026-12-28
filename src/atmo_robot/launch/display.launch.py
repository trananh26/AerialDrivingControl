"""Xem URDF robot bay–chạy trong RViz, không cần Gazebo/ArduPilot.

    ros2 launch atmo_robot display.launch.py              # demo φ quét 0 ↔ 90°
    ros2 launch atmo_robot display.launch.py demo:=false  # joint_states từ robot thật

Trên robot thật: chạy launch này với demo:=false, rviz:=false; driver servo/motor
phát /joint_states với fold_left_joint, fold_right_joint (encoder trục khớp),
wheel_1_joint, wheel_2_joint (encoder motor bánh phải/trái ÷ G); bánh 3, 4 là mimic.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = Path(get_package_share_directory("atmo_robot"))
    urdf = (pkg / "urdf" / "atmo.urdf").read_text()
    sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("demo", default_value="true", description="Chạy node demo joint_states."),
        DeclareLaunchArgument("rviz", default_value="true", description="Mở RViz."),
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              description="Dùng /clock (khi xem cùng Gazebo)."),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"use_sim_time": sim_time, "robot_description": urdf}], output="screen"),
        Node(package="atmo_robot", executable="atmo_urdf_demo.py",
             parameters=[{"use_sim_time": sim_time}],
             condition=IfCondition(LaunchConfiguration("demo"))),
        Node(package="rviz2", executable="rviz2",
             parameters=[{"use_sim_time": sim_time}],
             arguments=["-d", str(pkg / "config" / "atmo.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
