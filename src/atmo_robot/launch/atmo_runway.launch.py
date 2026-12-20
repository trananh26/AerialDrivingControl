"""Robot bay–chạy (atmo) trên world runway: Gazebo + ArduCopter SITL + MAVROS.

    ros2 launch atmo_robot atmo_runway.launch.py
    ros2 launch atmo_robot atmo_runway.launch.py phi0:=1.5708 z:=0.2   # đặt sẵn ở chế độ chạy
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_atmo = Path(get_package_share_directory("atmo_robot"))
    pkg_gazebo = Path(get_package_share_directory("ardupilot_gz_gazebo"))
    gz_launch = str(Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py")

    passthrough = ["phi0", "z", "morph_node", "use_mavros", "ground_fold_assist", "track_scale"]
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
    A = DeclareLaunchArgument
    return LaunchDescription([
        A("use_gz_sim_server", default_value="true", description="Chạy Gazebo server."),
        A("use_gz_sim_gui", default_value="true", description="Chạy Gazebo GUI."),
        A("spawn_robot", default_value="true", description="Spawn robot + SITL + ROS."),
        A("phi0", default_value="0.0", description="Góc gập ban đầu (rad)."),
        A("z", default_value="0.05", description="Độ cao spawn (m); ~0.2 nếu phi0 = π/2."),
        A("morph_node", default_value="true", description="Chạy atmo_morph_drive."),
        A("use_mavros", default_value="True", description="Chạy MAVROS."),
        A("track_scale", default_value="1.0", description="χ cho atmo_morph_drive."),
        A("ground_fold_assist", default_value="roll",
          description="Hỗ trợ gập trên đất: roll | thrust | both | none."),
        server, gui, robot,
    ])
