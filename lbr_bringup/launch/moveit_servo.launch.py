from typing import List

from launch import LaunchContext, LaunchDescription, LaunchDescriptionEntity
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.substitutions import FindExecutable, LaunchConfiguration, PathSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def hidden_setup(context: LaunchContext) -> List[LaunchDescriptionEntity]:
    model = LaunchConfiguration("model").perform(context)
    moveit_configs = (
        MoveItConfigsBuilder(
            robot_name=model,
            package_name=f"{model}_moveit_config",
        )
        .robot_description(
            (
                PathSubstitution(FindPackageShare("lbr_ros2_control"))
                / "system_integration"
                / model
                / f"{model}.xacro"
            ).perform(context),
        )
        .planning_pipelines(
            default_planning_pipeline="ompl",
            pipelines=["chomp", "pilz_industrial_motion_planner", "stomp", "ompl"],
        )
        .to_moveit_configs()
    )

    mode = LaunchConfiguration("mode").perform(context)
    robot_name = LaunchConfiguration("robot_name", default="lbr")

    # moveit servo node
    servo_node = Node(
        package="moveit_servo",
        executable="servo_node",
        output="screen",
        namespace=robot_name,
        parameters=[
            moveit_configs.robot_description_kinematics,
            moveit_configs.robot_description_semantic,
            {"use_sim_time": mode == "gazebo"},
            PathSubstitution(FindPackageShare("lbr_bringup"))
            / "config/moveit_servo.yaml",
            {
                "moveit_servo.use_gazebo": mode
                == "gazebo",  # we configure this parameter dynamically
            },
        ],
    )

    return [
        servo_node,
        # call start servo after servo node start
        RegisterEventHandler(
            OnProcessStart(
                target_action=servo_node,
                on_start=[
                    ExecuteProcess(
                        cmd=[
                            FindExecutable(name="ros2"),
                            "service",
                            "call",
                            PathSubstitution(robot_name) / "servo_node" / "start_servo",
                            "std_srvs/srv/Trigger",
                        ],
                        condition=IfCondition(
                            LaunchConfiguration("default_enable_servo")
                        ),
                    )
                ],
            ),
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                name="mode",
                default_value="mock",
                description="The mode to launch in.",
                choices=["mock", "hardware", "gazebo"],
            ),
            DeclareLaunchArgument(
                name="model",
                default_value="iiwa7",
                description="The LBR model in use.",
                choices=["iiwa7", "iiwa14", "med7", "med14"],
            ),
            DeclareLaunchArgument(
                name="default_enable_servo",
                default_value="true",
                description="Whether to enable the servo node by default.",
            ),
            OpaqueFunction(function=hidden_setup),
        ]
    )
