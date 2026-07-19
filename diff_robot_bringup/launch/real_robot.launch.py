import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('diff_robot_description')
    bringup_share = get_package_share_directory('diff_robot_bringup')

    default_model = os.path.join(desc_share, 'urdf', 'robot.xacro')
    default_rviz = os.path.join(bringup_share, 'rviz', 'diff_robot.rviz')
    ekf_yaml = os.path.join(bringup_share, 'config', 'ekf_real.yaml')

    # --- arguments ---
    model_arg = DeclareLaunchArgument('model', default_value=default_model)
    rviz_arg = DeclareLaunchArgument('use_rviz', default_value='false',
        description='The Pi is normally headless; use RViz on the dev laptop '
                    'over the network instead (matching ROS_DOMAIN_ID).')
    ekf_arg = DeclareLaunchArgument('use_ekf', default_value='true',
        description='Launch EKF (robot_localization). Unlike gazebo.launch.py, '
                    'this defaults to true: the ESP32 firmware never broadcasts '
                    'a tf2 transform, so EKF is the only source of '
                    'odom->base_footprint TF on real hardware, not optional.')
    teleop_arg = DeclareLaunchArgument('use_teleop', default_value='false',
        description='Launch keyboard teleop in a new xterm window')
    lidar_port_arg = DeclareLaunchArgument('lidar_serial_port', default_value='/dev/ttyAMA0',
        description='RPLidar A2M8 UART, wired directly to Pi GPIO14/15 (no USB adapter).')
    micro_ros_port_arg = DeclareLaunchArgument('micro_ros_port', default_value='/dev/ttyACM0',
        description='ESP32 native USB-CDC port. CONFIRM on-device with `ls /dev/tty*` '
                    'before/after plugging in the ESP32 - not guaranteed to be ttyACM0 '
                    'on every setup.')

    # --- robot_description from xacro (sim_mode off) ---
    robot_description = {
        'robot_description': ParameterValue(
            Command(['xacro ', LaunchConfiguration('model'), ' sim_mode:=false']),
            value_type=str)
    }

    # --- 1. robot_state_publisher ---
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description])

    # --- 2. RPLidar A2M8 (direct GPIO UART, no USB adapter) ---
    # Launched directly (not via rplidar_ros's IncludeLaunchDescription) since
    # that vendored launch file's frame_id override wasn't taking effect on
    # this Jazzy package build - scans kept publishing with frame_id="laser",
    # which doesn't exist anywhere in this robot's TF tree (only "lidar_link"
    # does), causing every /scan message to be silently dropped downstream
    # (RViz's tf2 message filter waits forever for a "laser" transform that
    # will never come, fills its queue, and drops 100% of messages). Setting
    # the parameter directly here removes that ambiguity entirely.
    rplidar = Node(
        package='rplidar_ros',
        executable='rplidar_composition',
        name='rplidar_composition',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('lidar_serial_port'),
            'serial_baudrate': 115200,
            'frame_id': 'lidar_link',
            'angle_compensate': True,
            'scan_mode': 'Standard',
        }])

    # --- 3. micro-ROS agent (ESP32 link: firmware/esp32_low_level_controller) ---
    micro_ros_agent = ExecuteProcess(
        cmd=['ros2', 'run', 'micro_ros_agent', 'micro_ros_agent',
             'serial', '--dev', LaunchConfiguration('micro_ros_port'), '-b', '115200'],
        output='screen')

    # --- 4. EKF (fuses ESP32 /odom + /imu/data; publishes odom->base_footprint TF) ---
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_localization',
        output='screen',
        parameters=[ekf_yaml, {'use_sim_time': False}],
        condition=IfCondition(LaunchConfiguration('use_ekf')))

    # --- 5. RViz (optional; normally run on the dev laptop instead) ---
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
        model_arg, rviz_arg, ekf_arg, teleop_arg, lidar_port_arg, micro_ros_port_arg,
        robot_state_publisher,
        rplidar,
        micro_ros_agent,
        ekf,
        rviz,
        teleop,
    ])
