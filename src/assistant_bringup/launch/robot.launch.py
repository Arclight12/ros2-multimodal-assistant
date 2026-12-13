"""Launch the robot-side half of the graph.

Runs on the Raspberry Pi next to the Zenoh router (``scripts/pi_robot.sh``):
``motion_planner_node`` and ``arm_controller_node``, or with
``planner:=false`` (the detection-only pick path) only
``arm_controller_node``, which is the only thing that touches the Arduino.
See ``docs/split_compute.md``.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Return the robot-side launch description (one or two nodes)."""
    bringup_dir = get_package_share_directory("assistant_bringup")
    config_dir = os.path.join(bringup_dir, "config")
    config = {
        name: os.path.join(config_dir, name)
        for name in ("system.yaml", "workspace.yaml", "robot.yaml")
    }

    def node(package, executable, name, parameters, overrides=None):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            parameters=[config["system.yaml"]]
            + [config[item] for item in parameters]
            + [
                {
                    "mock_mode": ParameterValue(
                        LaunchConfiguration("mock_mode"), value_type=bool
                    )
                }
            ]
            + (overrides or []),
        )

    def robot_nodes(context: LaunchContext, *args, **kwargs):
        # An empty serial_port keeps robot.yaml's value instead of clearing it.
        serial_port = LaunchConfiguration("serial_port").perform(context).strip()
        arm_overrides = [{"serial_port": serial_port}] if serial_port else []
        arm = node(
            "assistant_motion",
            "arm_controller_node",
            "arm_controller_node",
            ["robot.yaml"],
            arm_overrides,
        )
        if LaunchConfiguration("planner").perform(context).strip().lower() not in (
            "true",
            "1",
            "yes",
        ):
            # Detection-only path: the PC sends one pick per detected object, so
            # no motion planner is needed next to the serial adapter.
            return [arm]
        return [
            node(
                "assistant_motion",
                "motion_planner_node",
                "motion_planner_node",
                ["workspace.yaml", "robot.yaml"],
            ),
            arm,
        ]

    return LaunchDescription(
        [
            DeclareLaunchArgument("mock_mode", default_value="true"),
            DeclareLaunchArgument("serial_port", default_value=""),
            DeclareLaunchArgument("planner", default_value="false"),
            OpaqueFunction(function=robot_nodes),
        ]
    )
