import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('diff_robot_description')
    bringup_share = get_package_share_directory('diff_robot_bringup')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    default_model = os.path.join(desc_share, 'urdf', 'robot.xacro')
    default_world = os.path.join(bringup_share, 'worlds', 'empty.world')
    default_rviz = os.path.join(bringup_share, 'rviz', 'diff_robot.rviz')
    ekf_yaml = os.path.join(bringup_share, 'config', 'ekf.yaml')

    # --- arguments ---
    model_arg = DeclareLaunchArgument('model', default_value=default_model)
    world_arg = DeclareLaunchArgument('world', default_value=default_world)
    rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')
    ekf_arg = DeclareLaunchArgument('use_ekf', default_value='false',
        description='Launch EKF (robot_localization). Disabled by default due to a '
                    'missing libdiagnostic_updater.so system library.')
    teleop_arg = DeclareLaunchArgument('use_teleop', default_value='true',
        description='Launch keyboard teleop in a new xterm window')

    # --- robot_description from xacro (sim_mode on) ---
    robot_description = {
        'robot_description': ParameterValue(
            Command(['xacro ', LaunchConfiguration('model'), ' sim_mode:=true']),
            value_type=str)
    }

    # --- 1. Gazebo (standard gazebo_ros launch) ---
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_share, 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': LaunchConfiguration('world')}.items())

    # --- 2. robot_state_publisher ---
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description])

    # --- 3. Spawn robot in Gazebo ---
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        output='screen',
        arguments=[
            '-entity', 'diff_robot',
            '-topic', 'robot_description',
            '-x', '0', '-y', '0', '-z', '0.1',
        ])

    # --- 4. EKF (optional) ---
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_localization',
        output='screen',
        parameters=[ekf_yaml, {'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('use_ekf')))

    # --- 5. RViz ---
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', default_rviz],
        condition=IfCondition(LaunchConfiguration('use_rviz')))

    # --- 6. Keyboard teleop (opens in its own terminal window) ---
    teleop = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        prefix='gnome-terminal --title="Teleop" --wait -- ',
        condition=IfCondition(LaunchConfiguration('use_teleop')))

    return LaunchDescription([
        model_arg, world_arg, rviz_arg, ekf_arg, teleop_arg,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        ekf,
        rviz,
        teleop,
    ])
