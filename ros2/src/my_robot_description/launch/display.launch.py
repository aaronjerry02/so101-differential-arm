from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("my_robot_description")

    model_arg = DeclareLaunchArgument(
        "model",
        default_value=PathJoinSubstitution([pkg, "urdf", "SO101_W_DIFFERENTIAL_new.urdf"]),
        description="Absolute path to the robot URDF/xacro file.",
    )
    gui_arg = DeclareLaunchArgument(
        "gui",
        default_value="true",
        description="Start joint_state_publisher_gui to jog the joints.",
    )

    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", LaunchConfiguration("model")]),
        value_type=str,
    )

    return LaunchDescription([
        model_arg,
        gui_arg,
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            condition=IfCondition(LaunchConfiguration("gui")),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", PathJoinSubstitution([pkg, "rviz", "view_robot.rviz"])],
        ),
    ])
