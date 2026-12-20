"""Spawn robot bay–chạy (atmo) vào Gazebo, chạy ArduCopter SITL + MAVROS + bridge.

Dùng lại robots/robot.launch.py của ardupilot_gz_bringup.
"""
import math
import os
import tempfile
from typing import List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS_TO_ROBOT = [
    "use_gz_tf", "world_name", "model", "defaults", "synthetic_clock", "sim_address",
    "x", "y", "z", "R", "P", "Y", "instance", "sysid", "use_instance_dir", "use_mavros",
]


def generate_robot_launch_actions(context: LaunchContext, *args, **kwargs):
    pkg_atmo = get_package_share_directory("atmo_robot")
    pkg_bringup = get_package_share_directory("ardupilot_gz_bringup")

    robot_name = LaunchConfiguration("robot_name").perform(context)
    sim_address = LaunchConfiguration("sim_address").perform(context)
    phi0 = float(LaunchConfiguration("phi0").perform(context))

    sdf_file = os.path.join(pkg_atmo, "models", "atmo_with_ardupilot", "model.sdf")
    with open(sdf_file, "r") as fp:
        desc = fp.read()
    desc = desc.replace("<name>atmo</name>", f"<name>{robot_name}</name>")
    desc = desc.replace("<fdm_addr>127.0.0.1</fdm_addr>", f"<fdm_addr>{sim_address}</fdm_addr>")

    # include merge: các plugin servo/bánh nằm trong model://atmo, nên chèn nội dung
    # model atmo trực tiếp để đổi topic theo tên robot và góc gập ban đầu.
    with open(os.path.join(pkg_atmo, "models", "atmo", "model.sdf"), "r") as fp:
        base = fp.read()
    body = base.split('<model name="atmo">', 1)[1].rsplit("</model>", 1)[0]
    body = body.replace("/model/atmo/", f"/model/{robot_name}/")
    body = body.replace("<initial_position>0</initial_position>",
                        f"<initial_position>{phi0}</initial_position>")
    start = desc.index("<include merge=\"true\">")
    end = desc.index("</include>") + len("</include>")
    desc = desc[:start] + body.strip() + desc[end:]

    tmp = tempfile.NamedTemporaryFile("w", delete=False, suffix=".sdf")
    tmp.write(desc)
    tmp.close()

    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [PathJoinSubstitution([pkg_bringup, "launch", "robots", "robot.launch.py"])]
        ),
        launch_arguments={
            "sdf_file": tmp.name,
            "bridge_config_file": os.path.join(pkg_atmo, "config", "atmo_bridge.yaml"),
            "command": "arducopter",
            "robot_name": robot_name,
            **{k: LaunchConfiguration(k) for k in ARGS_TO_ROBOT},
        }.items(),
    )

    morph = Node(
        package="atmo_robot",
        executable="atmo_morph_drive.py",
        namespace=robot_name,
        parameters=[{"phi_initial": phi0,
                     "ground_fold_assist": LaunchConfiguration("ground_fold_assist"),
                     "track_scale": ParameterValue(LaunchConfiguration("track_scale"), value_type=float)}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("morph_node")),
    )
    return [robot, morph]


def generate_launch_arguments() -> List[DeclareLaunchArgument]:
    pkg_sitl = get_package_share_directory("ardupilot_sitl")
    pkg_atmo = get_package_share_directory("atmo_robot")
    defaults = (
        os.path.join(pkg_sitl, "config", "default_params", "copter.parm")
        + "," + os.path.join(pkg_atmo, "config", "gazebo-atmo.parm")
    )
    A = DeclareLaunchArgument
    return [
        A("model", default_value="json", description="Mô hình SITL ('json' cho Gazebo)."),
        A("defaults", default_value=defaults, description="File tham số mặc định SITL."),
        A("synthetic_clock", default_value="True"),
        A("sim_address", default_value="127.0.0.1"),
        A("instance", default_value="0", description="Instance SITL (+10·instance cổng)."),
        A("sysid", default_value="", description="SYSID_THISMAV."),
        A("use_instance_dir", default_value="False"),
        A("use_mavros", default_value="True", description="Chạy MAVROS."),
        A("track_scale", default_value="1.0",
          description="χ: hệ số giãn vết bánh bù trượt khi rẽ (atmo_morph_drive)."),
        A("use_gz_tf", default_value="true", description="Dùng TF từ Gazebo."),
        A("world_name", default_value="runway", description="Tên world."),
        A("robot_name", default_value="atmo", description="Tên model trong Gazebo."),
        A("phi0", default_value="0.0",
          description="Góc gập ban đầu φ (rad): 0 bay, 0.785 cất cánh, 1.5708 chạy."),
        A("ground_fold_assist", default_value="roll",
          description="Hỗ trợ gập trên đất: roll | thrust | both | none."),
        A("morph_node", default_value="true",
          description="Chạy node atmo_morph_drive (phi_ref, cmd_vel)."),
        A("x", default_value="0.0"),
        A("y", default_value="0.0"),
        A("z", default_value="0.05"),
        A("R", default_value="0.0"),
        A("P", default_value="0.0"),
        A("Y", default_value=f"{math.radians(90)}"),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        generate_launch_arguments() + [OpaqueFunction(function=generate_robot_launch_actions)]
    )
