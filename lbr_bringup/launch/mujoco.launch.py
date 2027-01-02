import os
import tempfile
from typing import List

import xacro
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def node_ros2_control(context: LaunchContext) -> List[Node]:
    # MuJoCo reads meshes from absolute paths, hence the MJCF is processed via xacro
    # (resolving $(find ...)) and written to a file that is passed to mujoco_ros2_control
    mjcf = xacro.process_file(
        os.path.join(
            FindPackageShare(LaunchConfiguration("mjcf_pkg")).perform(context),
            LaunchConfiguration("mjcf").perform(context),
        ),
        mappings={"robot_name": LaunchConfiguration("robot_name").perform(context)},
    ).toprettyxml(indent="  ")
    with tempfile.NamedTemporaryFile(
        mode="w", prefix="lbr_mujoco_", suffix=".xml", delete=False
    ) as f:
        f.write(mjcf)
        mujoco_model = f.name

    return [
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",  # MuJoCo has its own ros2_control_node
            output="screen",
            parameters=[
                {"use_sim_time": True},
                {"mujoco_model": mujoco_model},
                {"headless": LaunchConfiguration("headless")},
                PathSubstitution(FindPackageShare(LaunchConfiguration("ctrl_cfg_pkg")))
                / LaunchConfiguration("ctrl_cfg"),
            ],
            namespace=LaunchConfiguration("robot_name"),
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                name="model",
                default_value="iiwa7",
                description="The LBR model in use.",
                choices=["iiwa7", "iiwa14", "med7", "med14"],
            ),
            DeclareLaunchArgument(
                name="robot_name",
                default_value="lbr",
                description="The robot's name. Links in the tf tree will be prefixed as <robot_name>_link. Same applies to joints. The robot's name will be used as namespace.",
            ),
            DeclareLaunchArgument(
                name="init_jnt_pos_pkg",
                default_value="lbr_ros2_control",
                description="Package containing the initial_joint_positions.yaml file.",
            ),
            DeclareLaunchArgument(
                name="init_jnt_pos",
                default_value="config/initial_joint_positions.yaml",
                description="The relative path from sys_cfg_pkg to the initial_joint_positions.yaml file.",
            ),
            DeclareLaunchArgument(
                name="ctrl_cfg_pkg",
                default_value="lbr_ros2_control",
                description="Controller configuration package. The package containing the ctrl_cfg.",
            ),
            DeclareLaunchArgument(
                name="ctrl_cfg",
                default_value="config/controllers/mujoco.yaml",
                description="Relative path from ctrl_cfg_pkg to the controllers.",
            ),
            DeclareLaunchArgument(
                name="ctrl",
                default_value="joint_trajectory_controller",
                description="Desired default controller. One of specified in ctrl_cfg.",
                choices=[
                    "forward_position_controller",
                    "joint_trajectory_controller",
                ],
            ),
            DeclareLaunchArgument(
                name="mjcf_pkg",
                default_value="lbr_ros2_control",
                description="Package containing the MuJoCo model (MJCF xacro).",
            ),
            DeclareLaunchArgument(
                name="mjcf",
                default_value=[
                    "mjcf/",
                    LaunchConfiguration("model"),
                    ".xacro",
                ],
                description="Relative path from mjcf_pkg to the MuJoCo model (MJCF xacro). Processed with robot_name as xacro argument.",
            ),
            DeclareLaunchArgument(
                name="headless",
                default_value="false",
                description="Run the MuJoCo simulation without the viewer.",
                choices=["true", "false"],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[
                    {
                        "robot_description": Command(
                            [
                                FindExecutable(name="xacro"),
                                " ",
                                PathSubstitution(FindPackageShare("lbr_ros2_control"))
                                / "system_integration"
                                / LaunchConfiguration("model")
                                / LaunchConfiguration("model"),
                                ".xacro",
                                " robot_name:=",
                                LaunchConfiguration("robot_name"),
                                " mode:=mujoco",
                                " initial_joint_positions_path:=",
                                PathSubstitution(
                                    FindPackageShare(
                                        LaunchConfiguration("init_jnt_pos_pkg")
                                    )
                                )
                                / LaunchConfiguration(
                                    "init_jnt_pos",
                                ),
                            ]
                        )
                    },
                    {"use_sim_time": True},
                ],
                namespace=LaunchConfiguration("robot_name"),
            ),
            OpaqueFunction(function=node_ros2_control),
            Node(
                package="controller_manager",
                executable="spawner",
                output="screen",
                arguments=[
                    "joint_state_broadcaster",
                    LaunchConfiguration("ctrl"),
                    "--param-file",
                    PathSubstitution(
                        FindPackageShare(LaunchConfiguration("ctrl_cfg_pkg"))
                    )
                    / LaunchConfiguration("ctrl_cfg"),
                ],
                namespace=LaunchConfiguration("robot_name"),
            ),
        ]
    )
