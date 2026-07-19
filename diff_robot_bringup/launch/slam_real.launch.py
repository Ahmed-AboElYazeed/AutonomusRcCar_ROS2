import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Real-hardware SLAM mapping. Run this alongside real_robot.launch.py, which
# already provides robot_state_publisher, the RPLidar (/scan) and EKF
# (odom->base_footprint TF) - this file only adds slam_toolbox on top.


def generate_launch_description():
    bringup_share = get_package_share_directory('diff_robot_bringup')

    default_rviz = os.path.join(bringup_share, 'rviz', 'slam.rviz')
    slam_params = os.path.join(bringup_share, 'config', 'slam_toolbox_params.yaml')

    # --- arguments ---
    rviz_arg = DeclareLaunchArgument('use_rviz', default_value='false',
        description='The Pi is normally headless; use RViz on the dev laptop instead.')
    teleop_arg = DeclareLaunchArgument('use_teleop', default_value='false',
        description='Launch keyboard teleop in a new xterm window')

    # --- 1. SLAM Toolbox (async mode) ---
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params, {'use_sim_time': False}])

    # --- 2. RViz (optional; normally run on the dev laptop instead) ---
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', default_rviz],
        condition=IfCondition(LaunchConfiguration('use_rviz')))

    # --- 3. Keyboard teleop (opens in its own terminal window) ---
    teleop = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        prefix='gnome-terminal --title="Teleop" --wait -- ',
        condition=IfCondition(LaunchConfiguration('use_teleop')))

    return LaunchDescription([
        rviz_arg, teleop_arg,
        slam_toolbox,
        rviz,
        teleop,
    ])
