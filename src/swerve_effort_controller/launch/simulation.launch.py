from math import isfinite
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


SWERVE_CHASSIS_TYPE = "swerve_effort_controller/SwerveChassisController"
DUAL_YAW_TYPE = "swerve_effort_controller/DualYawController"


def load_yaml_mapping(path):
    try:
        with path.open(encoding="utf-8") as stream:
            data = yaml.safe_load(stream)
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(f"Cannot read {path}: {error}") from error
    if not isinstance(data, dict):
        raise RuntimeError(f"Expected a YAML mapping in {path}")
    return data


def profile_file(profile, data, key, *, optional=False):
    value = data.get(key)
    if value is None and optional:
        return None
    if not isinstance(value, str) or not value.strip():
        raise RuntimeError(f"{profile}: '{key}' must specify a file path")
    path = (profile.parent / Path(value).expanduser()).resolve()
    if not path.is_file():
        raise FileNotFoundError(f"{profile}: '{key}' file does not exist: {path}")
    return path


def controller_types(profile, data, config_path, config):
    names = data.get("controllers")
    if not isinstance(names, list) or any(
        not isinstance(name, str) or not name.strip() or "," in name for name in names
    ):
        raise RuntimeError(f"{profile}: 'controllers' must be a list of controller instance names")

    manager = config.get("controller_manager", config.get("/controller_manager"))
    parameters = manager.get("ros__parameters") if isinstance(manager, dict) else None
    if not isinstance(parameters, dict):
        raise RuntimeError(f"{config_path}: expected controller_manager.ros__parameters")

    configured = {}
    for name in dict.fromkeys(["joint_state_broadcaster", *(name.strip() for name in names)]):
        entry = parameters.get(name)
        plugin = entry.get("type") if isinstance(entry, dict) else None
        if not isinstance(plugin, str) or not plugin.strip():
            raise RuntimeError(f"{config_path}: controller '{name}' must declare a plugin type")
        configured[name] = plugin
    return configured


def yaw_parameters(profile, data):
    if "yaw_calibration" not in data:
        return {}

    calibration = data["yaw_calibration"]
    if not isinstance(calibration, dict) or set(calibration) != {"big", "small"}:
        raise RuntimeError(f"{profile}: yaw_calibration requires big and small entries")

    parameters = {}
    for axis in ("big", "small"):
        entry = calibration[axis]
        key = f"yaw_calibration.{axis}"
        if not isinstance(entry, dict) or set(entry) != {"joint", "sign", "zero"}:
            raise RuntimeError(f"{profile}: {key} requires joint, sign and zero")
        joint = entry["joint"]
        sign = entry["sign"]
        zero = entry["zero"]
        if not isinstance(joint, str) or not joint.strip():
            raise RuntimeError(f"{profile}: {key}.joint must be a nonempty joint name")
        if type(sign) not in (int, float) or sign not in (-1, 1):
            raise RuntimeError(f"{profile}: {key}.sign must be -1 or 1")
        try:
            valid_zero = type(zero) in (int, float) and isfinite(zero)
        except OverflowError:
            valid_zero = False
        if not valid_zero:
            raise RuntimeError(f"{profile}: {key}.zero must be a finite angle in radians")
        parameters.update({
            f"{axis}_yaw_joint": joint.strip(),
            f"{axis}_yaw_sign": float(sign),
            f"{axis}_yaw_zero": float(zero),
        })

    if parameters["big_yaw_joint"] == parameters["small_yaw_joint"]:
        raise RuntimeError(f"{profile}: yaw_calibration must name two distinct joints")
    return parameters


def stage_controller_config(path, config, controllers, actuator_config, calibration, profile):
    changed = False
    for name, plugin in controllers.items():
        yaw = calibration if plugin in (SWERVE_CHASSIS_TYPE, DUAL_YAW_TYPE) else {}
        overrides = dict(yaw)
        if actuator_config is not None and plugin == SWERVE_CHASSIS_TYPE:
            overrides["actuator_config"] = str(actuator_config)
        if not overrides:
            continue

        node_key = f"/{name}" if f"/{name}" in config and name not in config else name
        node = config.setdefault(node_key, {})
        if not isinstance(node, dict):
            raise RuntimeError(f"{path}: expected a parameter block for '{name}'")
        parameters = node.setdefault("ros__parameters", {})
        if not isinstance(parameters, dict):
            raise RuntimeError(f"{path}: expected '{name}.ros__parameters' to be a mapping")
        for key, value in yaw.items():
            if key in parameters and parameters[key] != value:
                raise RuntimeError(
                    f"{path}: '{name}.{key}' conflicts with {profile}:yaw_calibration. "
                    "Remove the controller entry and edit yaw_calibration instead."
                )
        parameters.update(overrides)
        changed = True

    if not changed:
        return path, []

    directory = TemporaryDirectory(prefix="xz-controller-params-")
    staged = Path(directory.name) / path.name
    with staged.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(config, stream, allow_unicode=True, sort_keys=False)
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=lambda _context: directory.cleanup()),
    ]))
    return staged, [cleanup]


def launch_robot(context, bringup_share):
    profile = Path(LaunchConfiguration("robot_config").perform(context)).expanduser().resolve()
    data = load_yaml_mapping(profile)
    urdf = profile_file(profile, data, "urdf")
    mjcf = profile_file(profile, data, "mjcf")
    controller_config = profile_file(profile, data, "controller_config")
    actuator_config = profile_file(profile, data, "actuator_config", optional=True)
    gamepad_config = profile_file(profile, data, "gamepad_config", optional=True)
    config = load_yaml_mapping(controller_config)
    controllers = controller_types(profile, data, controller_config, config)
    calibration = yaw_parameters(profile, data)
    if actuator_config is not None:
        motor_data = load_yaml_mapping(actuator_config)
        if not isinstance(motor_data.get("motors"), dict):
            raise RuntimeError(f"{actuator_config}: expected a 'motors' mapping")
    if gamepad_config is not None:
        gamepad = load_yaml_mapping(gamepad_config)
        node = gamepad.get("swerve_gamepad", gamepad.get("/swerve_gamepad"))
        parameters = node.get("ros__parameters") if isinstance(node, dict) else None
        if not isinstance(parameters, dict):
            raise RuntimeError(f"{gamepad_config}: expected swerve_gamepad.ros__parameters")
        joy_topic = parameters.get("joy_topic", "/joy")
        if not isinstance(joy_topic, str) or not joy_topic.strip():
            raise RuntimeError(f"{gamepad_config}: joy_topic must be a nonempty topic name")

    controller_config, actions = stage_controller_config(
        controller_config, config, controllers, actuator_config, calibration, profile
    )
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup_share / "launch" / "sim.launch.py")),
        launch_arguments={
            "robot_urdf": str(urdf),
            "mujoco_model": str(mjcf),
            "controller_config": str(controller_config),
            "controllers": ",".join(controllers),
            "headless": LaunchConfiguration("headless"),
        }.items(),
    ))
    if gamepad_config is not None:
        actions.extend([
            Node(
                package="joy",
                executable="game_controller_node",
                name="joy_node",
                parameters=[{
                    "device_id": ParameterValue(LaunchConfiguration("device_id"), value_type=int),
                    "deadzone": 0.0,
                    "autorepeat_rate": 20.0,
                }],
                remappings=[("joy", joy_topic)],
                output="screen",
                condition=IfCondition(LaunchConfiguration("start_joy")),
            ),
            Node(
                package="swerve_effort_controller",
                executable="swerve_gamepad",
                name="swerve_gamepad",
                parameters=[str(gamepad_config)],
                output="screen",
            ),
        ])
    return actions


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("xz_mujoco_bringup"))
    # -----------------------------------Custom--------------------
    # 默认选择当前车型，也可在命令行传 robot_config:=/path/to/robot.yaml。
    default_profile = bringup_share / "description" / "swerve_vehicle_description" / "robot.yaml"
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_config", default_value=str(default_profile),
            description="Robot YAML manifest. Its file paths are relative to the manifest.",
        ),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("device_id", default_value="0", description="SDL gamepad index"),
        DeclareLaunchArgument(
            "start_joy", default_value="true", choices=["true", "false"],
            description="Start the gamepad driver when /joy is not supplied by another node",
        ),
        OpaqueFunction(function=launch_robot, args=[bringup_share]),
    ])
