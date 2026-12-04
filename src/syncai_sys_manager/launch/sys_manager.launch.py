# Launch the syncai_sys_manager node — hosts the WiFi management services
# (scan_wifi / connect_wifi) and mDNS publishing.
#
# robot_id is read from the system config INI at launch time and is used both
# as the node namespace and as the `robot_id` node parameter; the node
# publishes <robot_id>.local over mDNS.

import configparser
import os

from launch import LaunchDescription
from launch import logging as launch_logging
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Absolute path so the INI resolves no matter what cwd the launch is started
# from — the old relative path only worked because every entrypoint happened
# to run from the workspace root. ~/robot_ws is the workspace inside the robot
# container, where docker-compose bind-mounts the per-robot instance INI over
# config/system.ini.
DEFAULT_SYSTEM_INI = os.path.expanduser("~/robot_ws/config/system.ini")
FALLBACK_ROBOT_ID = "default_robot"
FALLBACK_ROBOT_MODEL = "g23"

logger = launch_logging.get_logger("sys_manager.launch")


def read_robot_id(config_path: str) -> str:
    config = configparser.ConfigParser()
    if not config.read(config_path):
        logger.warning(
            f"System config '{config_path}' not found; "
            f"falling back to robot_id '{FALLBACK_ROBOT_ID}'"
        )
        return FALLBACK_ROBOT_ID

    robot_id = config.get("system", "robot_id", fallback="").strip()
    if not robot_id:
        logger.warning(
            f"No [system] robot_id in '{config_path}'; "
            f"falling back to '{FALLBACK_ROBOT_ID}'"
        )
        return FALLBACK_ROBOT_ID

    return robot_id


def read_robot_model(config_path: str) -> str:
    """[system] robot_model, lower-cased; a missing key is a G23 (bringup's rule)."""
    config = configparser.ConfigParser()
    config.read(config_path)
    model = config.get("system", "robot_model", fallback="").strip().lower()
    if not model:
        logger.warning(
            f"No [system] robot_model in '{config_path}'; "
            f"falling back to '{FALLBACK_ROBOT_MODEL}'"
        )
        return FALLBACK_ROBOT_MODEL
    return model


def launch_setup(context, *args, **kwargs):
    # LaunchConfiguration values only resolve inside an OpaqueFunction, and we
    # need the resolved path here to parse the INI at launch time.
    config_path = LaunchConfiguration("system_config").perform(context)
    robot_id = read_robot_id(config_path)

    sys_manager_node = Node(
        package="syncai_sys_manager",
        executable="sys_manager_node",
        namespace=robot_id,
        output="screen",
        # robot_model picks the session windows a spec marks with `models:`.
        parameters=[
            {"robot_id": robot_id, "robot_model": read_robot_model(config_path)}
        ],
    )

    return [sys_manager_node]


def generate_launch_description():
    declare_system_config = DeclareLaunchArgument(
        "system_config",
        default_value=DEFAULT_SYSTEM_INI,
        description="Path to the system INI file providing [system] robot_id",
    )

    return LaunchDescription(
        [
            declare_system_config,
            OpaqueFunction(function=launch_setup),
        ]
    )
