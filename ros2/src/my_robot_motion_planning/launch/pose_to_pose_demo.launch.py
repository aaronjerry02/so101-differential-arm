"""Run the pose-to-pose demo node against an already running MoveIt (demo.launch.py)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "SO101_W_DIFFERENTIAL_new", package_name="my_robot_moveit_config"
    ).to_moveit_configs()

    params_file = DeclareLaunchArgument(
        "params_file",
        default_value=PathJoinSubstitution(
            [FindPackageShare("my_robot_motion_planning"), "config", "demo_params.yaml"]
        ),
    )

    demo = Node(
        package="my_robot_motion_planning",
        executable="pose_to_pose_demo",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            LaunchConfiguration("params_file"),
        ],
    )
    return LaunchDescription([params_file, demo])
