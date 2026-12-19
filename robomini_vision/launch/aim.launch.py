#!/usr/bin/env python3
"""启动 ROBOMINI 能量机关视觉节点。

典型用法（先构建仿真与本包）：

    source /opt/ros/jazzy/setup.bash
    source ros2_ws/install/setup.bash
    ros2 launch robomini_vision aim.launch.py side:=blue show:=true

启动参数：
    side      控制方：blue 或 red；必须与仿真的 side 参数一致。
    show      true 显示 OpenCV 窗口；false 为无窗口模式（改看 /aim/annotated）。
    control   true 发布 /vision_to_gimbal 控制云台。
    fire      true 在瞄准误差进入容差后允许发射。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_path = PathJoinSubstitution(
        [FindPackageShare("robomini_vision"), "config", "aim.yaml"]
    )

    arguments = [
        DeclareLaunchArgument(
            "side",
            default_value="blue",
            description="控制方：blue 或 red（必须与 sim.launch.py 一致）。",
        ),
        DeclareLaunchArgument(
            "show",
            default_value="true",
            description="显示 OpenCV 实时窗口。",
        ),
        DeclareLaunchArgument(
            "control",
            default_value="true",
            description="发布 /vision_to_gimbal 来控制云台瞄准。",
        ),
        DeclareLaunchArgument(
            "fire",
            default_value="true",
            description="待激活靶进入瞄准容差后发射。",
        ),
    ]

    parameters = [
        config_path,
        {
            "side": LaunchConfiguration("side"),
            "show_window": ParameterValue(LaunchConfiguration("show"), value_type=bool),
            "control_enabled": ParameterValue(
                LaunchConfiguration("control"), value_type=bool
            ),
            "fire_enabled": ParameterValue(LaunchConfiguration("fire"), value_type=bool),
            "use_sim_time": True,
        },
    ]

    aim_node = Node(
        package="robomini_vision",
        executable="aim_node",
        name="aim_node",
        output="screen",
        parameters=parameters,
    )

    return LaunchDescription(arguments + [aim_node])
