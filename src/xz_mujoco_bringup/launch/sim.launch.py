from pathlib import Path
from xml.etree import ElementTree

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue


PROFILE_CONTROLLERS = {
    "arm": "arm_controller",
    "diff_drive": "diff_drive_controller",
    "mecanum": "mecanum_drive_controller",
    "ackermann": "ackermann_steering_controller",
    "gripper": "gripper_controller",
}


def input_file(context, name, default=None):
    value = LaunchConfiguration(name).perform(context).strip()
    if not value and default is None:
        raise RuntimeError(f"The selected profile requires a file for {name}:=<path>.")

    path = Path(value).expanduser().resolve() if value else default
    if not path.is_file():
        raise FileNotFoundError(f"{name}: {path}")
    return path


def robot_description(urdf, model, headless):
    robot = ElementTree.fromstring(xacro.process_file(str(urdf)).toxml())
    hardware = [
        entry for entry in robot.findall("./ros2_control/hardware")
        if entry.findtext("plugin", "").strip() == "mujoco_ros2_control/MujocoSystemInterface"
    ]
    if not hardware:
        raise RuntimeError(f"{urdf} must declare the MujocoSystemInterface hardware plugin.")

    for entry in hardware:
        for name, value in {"mujoco_model": str(model), "headless": headless}.items():
            parameter = entry.find(f"param[@name='{name}']")
            if parameter is None:
                parameter = ElementTree.SubElement(entry, "param", name=name)
            parameter.text = value

    return ParameterValue(ElementTree.tostring(robot, encoding="unicode"), value_type=str)


def launch_simulation(context):
    share = Path(get_package_share_directory("xz_mujoco_bringup"))
    profile = LaunchConfiguration("profile").perform(context)
    example = share / "description" if profile == "arm" else None
    urdf = input_file(context, "robot_urdf", example / "arm.urdf" if example else None)
    model = input_file(context, "mujoco_model", example / "arm.xml" if example else None)
    config = input_file(context, "controller_config", share / "config" / f"{profile}.yaml")

    requested = LaunchConfiguration("controllers").perform(context)
    selected = [name.strip() for name in requested.split(",") if name.strip()]
    controllers = list(dict.fromkeys([
        "joint_state_broadcaster",
        *(selected or [PROFILE_CONTROLLERS[profile]]),
    ]))

    headless = LaunchConfiguration("headless").perform(context)
    description = robot_description(urdf, model, headless)
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": description,
                "use_sim_time": True,
            }],
        ),
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            output="screen",
            remappings=[("~/robot_description", "/robot_description")],
            parameters=[ParameterFile(str(config)), {"use_sim_time": True}],
            on_exit=Shutdown(),
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            output="screen",
            arguments=[*controllers, "--param-file", str(config), "--controller-manager-timeout", "30"],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("profile", default_value="arm", choices=list(PROFILE_CONTROLLERS)),
        DeclareLaunchArgument("robot_urdf", default_value="", description="Robot URDF or Xacro path"),
        DeclareLaunchArgument("mujoco_model", default_value="", description="MuJoCo MJCF scene path"),
        DeclareLaunchArgument("controller_config", default_value="", description="Controller YAML override"),
        DeclareLaunchArgument("controllers", default_value="", description="Comma-separated controllers to activate"),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=launch_simulation),
    ])
