"""Robot bay–chạy (atmo) trên world runway: Gazebo + ArduCopter SITL + MAVROS + RViz.

    ros2 launch atmo_robot atmo_runway.launch.py
    ros2 launch atmo_robot atmo_runway.launch.py rviz:=false gui:=false
    ros2 launch atmo_robot atmo_runway.launch.py phi0:=1.5708 z:=0.2   # đặt sẵn ở chế độ chạy
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_atmo = Path(get_package_share_directory("atmo_robot"))
    pkg_gazebo = Path(get_package_share_directory("ardupilot_gz_gazebo"))
    gz_launch = str(Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py")
    rviz_cfg = str(pkg_atmo / "config" / "atmo_runway.rviz")

    passthrough = ["phi0", "z", "morph_node", "use_mavros", "ground_fold_assist", "track_scale",
                   "bridge_clock", "robot_name"]
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(pkg_atmo / "launch" / "robots" / "atmo.launch.py")),
        launch_arguments={k: LaunchConfiguration(k) for k in passthrough}.items(),
        condition=IfCondition(LaunchConfiguration("spawn_robot")),
    )
    server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={"gz_args": f"-v4 -s -r {pkg_gazebo / 'worlds' / 'runway.sdf'}"}.items(),
        condition=IfCondition(LaunchConfiguration("use_gz_sim_server")),
    )
    gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={"gz_args": "-v4 -g"}.items(),
        condition=IfCondition(LaunchConfiguration("use_gz_sim_gui")),
    )
    # RViz trong namespace robot, đọc /tf của chính nó (như x500_runway.launch.py).
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        namespace=LaunchConfiguration("robot_name"),
        arguments=["-d", LaunchConfiguration("rviz_config")],
        condition=IfCondition(LaunchConfiguration("rviz")),
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
    )
    A = DeclareLaunchArgument
    return LaunchDescription([
        A("use_gz_sim_server", default_value="true", description="Chạy Gazebo server."),
        A("use_gz_sim_gui", default_value="true", description="Chạy Gazebo GUI."),
        A("spawn_robot", default_value="true", description="Spawn robot + SITL + ROS."),
        A("rviz", default_value="true", description="Mở RViz."),
        A("rviz_config", default_value=rviz_cfg, description="File cấu hình RViz."),
        A("robot_name", default_value="atmo", description="Tên model trong Gazebo."),
        A("phi0", default_value="1.5708",
          description="Góc gập ban đầu (rad): 1.5708 = dạng xe, cánh gập hẳn; 0 = bay."),
        A("z", default_value="0.18",
          description="Độ cao spawn (m): 0.175 cho dạng xe gập hẳn, 0.05 khi bay."),
        A("morph_node", default_value="true", description="Chạy atmo_morph_drive."),
        A("bridge_clock", default_value="true", description="Bridge /clock của Gazebo sang ROS."),
        A("use_mavros", default_value="True", description="Chạy MAVROS."),
        A("track_scale", default_value="1.0", description="χ cho atmo_morph_drive."),
        A("ground_fold_assist", default_value="roll",
          description="Hỗ trợ gập trên đất: roll | thrust | both | none."),
        server, gui, robot, rviz,
    ])
