"""Chạy trọn nhiệm vụ của robot bay–chạy trên Gazebo + ArduPilot SITL.

    ros2 launch atmo_control sim_mission.launch.py controller:=adrc
    ros2 launch atmo_control sim_mission.launch.py controller:=smc gui:=false

Launch này:
  1. chép lua/atmo_passthrough.lua vào ./scripts/ của thư mục đang chạy (SITL đọc
     script Lua từ <thư mục chạy>/scripts/);
  2. mở Gazebo + robot + SITL + MAVROS + atmo_morph_drive (atmo_robot/atmo_runway.launch.py);
  3. mở RViz (rviz.launch.py; tắt bằng rviz:=false);
  4. chạy node atmo_mission với config/mission.yaml và bộ điều khiển đã chọn.
"""
import os
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def copy_lua(context):
    src = os.path.join(get_package_share_directory("atmo_control"), "lua", "atmo_passthrough.lua")
    dst_dir = os.path.join(os.getcwd(), "scripts")
    os.makedirs(dst_dir, exist_ok=True)
    shutil.copy(src, dst_dir)
    print(f"[sim_mission] đã chép atmo_passthrough.lua vào {dst_dir}")
    return []


def generate_launch_description():
    pkg = get_package_share_directory("atmo_control")
    runway = os.path.join(get_package_share_directory("atmo_robot"), "launch", "atmo_runway.launch.py")
    params = LaunchConfiguration("params")
    return LaunchDescription([
        DeclareLaunchArgument("controller", default_value="pid",
                              description="pid | smc | adrc | rbf_adrc | fuzzy_adrc | fuzzy_smc | rbf_smc"),
        DeclareLaunchArgument("gui", default_value="true", description="Mở cửa sổ Gazebo."),
        DeclareLaunchArgument("rviz", default_value="true", description="Mở RViz (rviz.launch.py)."),
        DeclareLaunchArgument("params", default_value=os.path.join(pkg, "config", "mission.yaml")),
        DeclareLaunchArgument("track_scale", default_value="3.2",
                              description="χ: giãn vết bánh bù trượt khi rẽ (đo trên Gazebo: 3,2)."),
        DeclareLaunchArgument("mission_delay", default_value="5.0",
                              description="Chờ (s) trước khi chạy node nhiệm vụ."),
        OpaqueFunction(function=copy_lua),
        # Đặt RViz TRƯỚC: launch_arguments của IncludeLaunchDescription ghi đè
        # launch configuration toàn cục, nên rviz:=false truyền cho atmo_runway
        # (bên dưới) sẽ làm include này bị bỏ qua nếu nó đứng sau.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, "launch", "rviz.launch.py")),
            condition=IfCondition(LaunchConfiguration("rviz"))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(runway),
            launch_arguments={"use_gz_sim_gui": LaunchConfiguration("gui"), "phi0": "1.5708",
                              "z": "0.18", "use_mavros": "True", "morph_node": "true",
                              "ground_fold_assist": "roll", "rviz": "false",
                              "track_scale": LaunchConfiguration("track_scale")}.items()),
        TimerAction(period=LaunchConfiguration("mission_delay"), actions=[Node(
            package="atmo_control", executable="atmo_mission", namespace="atmo", output="screen",
            # Đồng hồ thực, không dùng use_sim_time: /clock của Gazebo tới 1 kHz, quá tải Python
            parameters=[params, {"controller": LaunchConfiguration("controller")}])]),
    ])
