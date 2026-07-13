import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('diff_robot_description')
    bringup_share = get_package_share_directory('diff_robot_bringup')

    default_model = os.path.join(desc_share, 'urdf', 'robot.xacro')
    default_rviz = os.path.join(bringup_share, 'rviz', 'diff_robot.rviz')

    model_arg = DeclareLaunchArgument(
        'model', default_value=default_model,
        description='Absolute path to the robot xacro file')
    sim_arg = DeclareLaunchArgument(
        'sim_mode', default_value='false',
        description='true = Gazebo ros2_control, false = mock_components')
    rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Whether to launch RViz')

    # Process the xacro (evaluates sim_mode at launch time). Wrap in
    # ParameterValue(value_type=str) so launch_ros does not try to YAML-parse the XML.
    robot_description = {
        'robot_description': ParameterValue(
            Command([
                'xacro ', LaunchConfiguration('model'),
                ' sim_mode:=', LaunchConfiguration('sim_mode')]),
            value_type=str)
    }

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description])

    # joint_state_publisher_gui lets you spin the wheels in RViz for verification.
    jsp = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', default_rviz],
        condition=IfCondition(LaunchConfiguration('use_rviz')))

    return LaunchDescription([
        model_arg, sim_arg, rviz_arg,
        robot_state_publisher, jsp, rviz,
    ])
