from pathlib import Path

import yaml
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    workspace_root = Path(__file__).resolve().parents[5]

    config_file = workspace_root / "config" / "vehicle.yaml"

    if not config_file.is_file():
        raise FileNotFoundError(
            f"Vehicle configuration not found: {config_file}"
        )

    config = yaml.safe_load(config_file.read_text())
    dv = config.get("/dv_controller", {}).get("ros__parameters", {}).get("enable_dv", False)
    # controller i dv_controller publikują te same setpointy: zawsze tylko jeden z nich
    executables = ["dv_odometry", "dv_trajectory", "dv_controller"] if dv else ["controller"]

    return LaunchDescription([
        Node(
            package="putm_controller",
            executable=name,
            name=name,
            parameters=[str(config_file)],
            output="screen",
        )
        for name in executables
    ])
