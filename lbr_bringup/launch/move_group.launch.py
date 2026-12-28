from typing import List

from launch import LaunchContext, LaunchDescription, LaunchDescriptionEntity
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def hidden_setup(context: LaunchContext) -> List[LaunchDescriptionEntity]:
    model = LaunchConfiguration("model").perform(context)
    moveit_configs_builder = (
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
    moveit_configs = moveit_configs_builder.to_moveit_configs()

    use_sim_time = LaunchConfiguration("mode").perform(context) == "gazebo"
    robot_name = LaunchConfiguration("robot_name")

    return [
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[
                moveit_configs_builder.to_dict(),
                {
                    "publish_robot_description_semantic": True,
                    "allow_trajectory_execution": LaunchConfiguration(
                        "allow_trajectory_execution"
                    ),
                    # Note: Wrapping the following values is necessary so that the parameter value can be the empty string
                    "capabilities": ParameterValue(
                        LaunchConfiguration("capabilities"), value_type=str
                    ),
                    "disable_capabilities": ParameterValue(
                        LaunchConfiguration("disable_capabilities"), value_type=str
                    ),
                    # Publish the planning scene of the physical robot so that rviz plugin can know actual robot
                    "publish_planning_scene": LaunchConfiguration(
                        "publish_monitored_planning_scene"
                    ),
                    "publish_geometry_updates": LaunchConfiguration(
                        "publish_monitored_planning_scene"
                    ),
                    "publish_state_updates": LaunchConfiguration(
                        "publish_monitored_planning_scene"
                    ),
                    "publish_transforms_updates": LaunchConfiguration(
                        "publish_monitored_planning_scene"
                    ),
                    "monitor_dynamics": False,
                },
                {"use_sim_time": use_sim_time},
            ],
            namespace=robot_name,
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=[
                "-d",
                PathSubstitution(FindPackageShare(f"{model}_moveit_config"))
                / "config/moveit.rviz",
            ],
            parameters=[
                moveit_configs.planning_pipelines,
                moveit_configs.robot_description_kinematics,
                {"use_sim_time": use_sim_time},
            ],
            remappings=[
                (
                    "display_planned_path",
                    PathSubstitution(robot_name) / "display_planned_path",
                ),
                ("joint_states", PathSubstitution(robot_name) / "joint_states"),
                (
                    "monitored_planning_scene",
                    PathSubstitution(robot_name) / "monitored_planning_scene",
                ),
                ("planning_scene", PathSubstitution(robot_name) / "planning_scene"),
                (
                    "planning_scene_world",
                    PathSubstitution(robot_name) / "planning_scene_world",
                ),
                (
                    "robot_description",
                    PathSubstitution(robot_name) / "robot_description",
                ),
                (
                    "robot_description_semantic",
                    PathSubstitution(robot_name) / "robot_description_semantic",
                ),
                (
                    "recognized_object_array",
                    PathSubstitution(robot_name) / "recognized_object_array",
                ),
            ],
            condition=IfCondition(LaunchConfiguration("rviz")),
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
                name="robot_name",
                default_value="lbr",
                description="The robot's name.",
            ),
            DeclareLaunchArgument(
                name="rviz",
                default_value="false",
                description="Whether to launch RViz.",
            ),
            DeclareLaunchArgument(
                name="allow_trajectory_execution",
                default_value="true",
            ),
            DeclareLaunchArgument(
                name="capabilities",
                default_value="",
                description="Non-default space separated non-default list of MoveGroup capabilities.",
            ),
            DeclareLaunchArgument(
                name="disable_capabilities",
                default_value="",
                description="Disable MoveGroup capabilities, space separated list.",
            ),
            DeclareLaunchArgument(
                name="monitor_dynamics",
                default_value="false",
                description="Whether to copy robot dynamics into MoveGroup.",
            ),
            DeclareLaunchArgument(
                name="publish_monitored_planning_scene",
                default_value="true",
            ),
            OpaqueFunction(function=hidden_setup),
        ]
    )
