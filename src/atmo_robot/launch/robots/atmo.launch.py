"""Spawn robot bay–chạy (atmo) vào Gazebo, chạy ArduCopter SITL + MAVROS + bridge.

Dùng lại robots/robot.launch.py của ardupilot_gz_bringup.
"""
import math
import os
import re
import tempfile
import xml.etree.ElementTree as ET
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


def _inline_include(text, models_dir, expand=("atmo",), depth=0):
    """Thay <include merge="true"><uri>model://X</uri></include> bằng nội dung <model> X
    khi X nằm trong `expand`; các include khác giữ nguyên để Gazebo tự resolve.

    Launch cần sửa chuỗi bên trong (tên robot, topic, φ0) nên phải mở sẵn tầng
    atmo_with_ardupilot → atmo; tầng atmo → atmo_base để nguyên (không cần sửa).
    """
    def _model_body(path, name):
        """Nội dung trong <model name="name"> của SDF, bỏ XML declaration/comment."""
        root = ET.parse(path).getroot()
        m = root.find(f"model[@name='{name}']") if root.tag == "sdf" else root
        return "".join(ET.tostring(ch, encoding="unicode") for ch in list(m))

    text = re.sub(r"<\?xml[^>]*\?>", "", text)   # bỏ khai báo XML lồng khi ghép
    out = []
    while True:
        start = text.find('<include merge="true">')
        if start < 0:
            out.append(text)
            break
        end = text.index("</include>", start) + len("</include>")
        block = text[start:end]
        uri = block.split("<uri>", 1)[1].split("</uri>", 1)[0].strip()
        name = uri[len("model://"):] if uri.startswith("model://") else ""
        out.append(text[:start])
        if name in expand and depth < 8:
            inner = _model_body(os.path.join(models_dir, name, "model.sdf"), name)
            out.append(_inline_include(inner, models_dir, expand, depth + 1))
        else:
            out.append(block)
        text = text[end:]
    return "".join(out)


def _sdf_children(path: str, name: str) -> str:
    """Các phần tử con của <model name> trong file SDF, dạng chuỗi."""
    root = ET.parse(path).getroot()
    m = root.find(f"model[@name='{name}']") if root.tag == "sdf" else root
    return "".join(ET.tostring(ch, encoding="unicode") for ch in list(m))


def generate_robot_launch_actions(context: LaunchContext, *args, **kwargs):
    pkg_atmo = get_package_share_directory("atmo_robot")
    pkg_bringup = get_package_share_directory("ardupilot_gz_bringup")

    robot_name = LaunchConfiguration("robot_name").perform(context)
    sim_address = LaunchConfiguration("sim_address").perform(context)
    phi0 = float(LaunchConfiguration("phi0").perform(context))

    # Ghép các tầng atmo_with_ardupilot + atmo thành một khối <model> duy nhất để
    # sửa chuỗi bên trong (tên robot, topic, φ0). atmo_base để nguyên: Gazebo tự
    # resolve <include> còn lại qua GZ_SIM_RESOURCE_PATH.
    models_dir = os.path.join(pkg_atmo, "models")
    body = _inline_include(_sdf_children(os.path.join(models_dir, "atmo_with_ardupilot",
                                                    "model.sdf"), "atmo_with_ardupilot"),
                           models_dir)
    body = body.replace("/model/atmo/", f"/model/{robot_name}/")
    body = body.replace("<fdm_addr>127.0.0.1</fdm_addr>", f"<fdm_addr>{sim_address}</fdm_addr>")
    body = body.replace("<initial_position>0</initial_position>",
                        f"<initial_position>{phi0}</initial_position>")
    desc = ('<?xml version="1.0"?>\n<sdf version="1.9">\n'
            f'  <model name="{robot_name}">\n' + body.strip() + "\n  </model>\n</sdf>\n")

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
        parameters=[{"use_sim_time": True,
                     "phi_initial": phi0,
                     "ground_fold_assist": LaunchConfiguration("ground_fold_assist"),
                     "track_scale": ParameterValue(LaunchConfiguration("track_scale"), value_type=float)}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("morph_node")),
    )

    # /clock: atmo_bridge chạy trong namespace robot nên chỉ ra /<robot>/clock.
    # Bridge này chạy ở namespace gốc để /clock thật sự cấp giờ mô phỏng.
    clock = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": os.path.join(pkg_atmo, "config", "clock_bridge.yaml")}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("bridge_clock")),
    )
    return [robot, morph, clock]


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
        A("phi0", default_value="1.5708",
          description="Góc gập ban đầu φ (rad): 0 bay, 0.785 cất cánh, 1.5708 chạy (gập hẳn)."),
        A("ground_fold_assist", default_value="roll",
          description="Hỗ trợ gập trên đất: roll | thrust | both | none."),
        A("morph_node", default_value="true",
          description="Chạy node atmo_morph_drive (phi_ref, cmd_vel)."),
        A("bridge_clock", default_value="true",
          description="Bridge /clock của Gazebo sang ROS ở namespace gốc."),
        A("x", default_value="0.0"),
        A("y", default_value="0.0"),
        A("z", default_value="0.18",
          description="Độ cao spawn (m): 0.175 cho dạng xe gập hẳn (φ0 = π/2), 0.05 khi bay (φ0 = 0)."),
        A("R", default_value="0.0"),
        A("P", default_value="0.0"),
        A("Y", default_value=f"{math.radians(90)}"),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        generate_launch_arguments() + [OpaqueFunction(function=generate_robot_launch_actions)]
    )
