from typing import List

from launch import LaunchContext, LaunchDescription, LaunchDescriptionEntity
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def hidden_setup(context: LaunchContext) -> List[LaunchDescriptionEntity]:
    model = LaunchConfiguration("model").perform(context)
    mode = LaunchConfiguration("mode").perform(context)

    # generate moveit configs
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
    )

    # launch demo node
    return [
        Node(
            package="lbr_moveit_cpp",
            executable="hello_moveit",
            parameters=[
                moveit_configs.to_dict(),
                {"use_sim_time": mode == "gazebo"},
                {"robot_name": LaunchConfiguration("robot_name", default="lbr")},
            ],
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
                name="mode",
                default_value="mock",
                description="The mode to launch in.",
                choices=["mock", "hardware", "gazebo"],
            ),
            OpaqueFunction(function=hidden_setup),
        ]
    )
