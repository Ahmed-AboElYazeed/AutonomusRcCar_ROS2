import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    desc_share = get_package_share_directory('diff_robot_description')
    bringup_share = get_package_share_directory('diff_robot_bringup')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    default_model = os.path.join(desc_share, 'urdf', 'robot.xacro')
    default_world = os.path.join(bringup_share, 'worlds', 'slam_test.world')
    default_rviz = os.path.join(bringup_share, 'rviz', 'slam.rviz')
    nav2_params = os.path.join(bringup_share, 'config', 'nav2_params.yaml')
    slam_params = os.path.join(bringup_share, 'config', 'slam_toolbox_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    slam = LaunchConfiguration('slam')
    map_yaml = LaunchConfiguration('map')

    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
    ]

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # --- arguments ---
    declare_model_arg = DeclareLaunchArgument('model', default_value=default_model)
    declare_world_arg = DeclareLaunchArgument('world', default_value=default_world)
    declare_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')
    declare_slam_arg = DeclareLaunchArgument('slam', default_value='true',
        description='Run SLAM instead of localization with a saved map')
    declare_map_arg = DeclareLaunchArgument('map', default_value='',
        description='Full path to map yaml file (used when slam:=false)')
    declare_params_arg = DeclareLaunchArgument('params_file', default_value=nav2_params)
    declare_use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    declare_autostart_arg = DeclareLaunchArgument('autostart', default_value='true')

    # --- robot_description from xacro ---
    robot_description = {
        'robot_description': ParameterValue(
            Command(['xacro ', LaunchConfiguration('model'), ' sim_mode:=true']),
            value_type=str)
    }

    # --- 1. Gazebo ---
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

    # --- 3. Spawn robot ---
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

    # --- 4. SLAM (or map_server + AMCL) ---
    # When slam:=true, use slam_toolbox in mapping mode
    # When slam:=false, use map_server + AMCL with a saved map
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params, {'use_sim_time': use_sim_time}],
        condition=IfCondition(slam))

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'yaml_filename': map_yaml}],
        remappings=remappings,
        condition=UnlessCondition(slam))

    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        output='screen',
        parameters=[nav2_params, {'use_sim_time': use_sim_time}],
        remappings=remappings,
        condition=UnlessCondition(slam))

    lifecycle_manager_slam = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'autostart': autostart,
                      'node_names': ['map_server', 'amcl']}],
        condition=UnlessCondition(slam))

    # --- 5. Navigation stack ---
    configured_params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        root_key='',
        param_rewrites={'use_sim_time': use_sim_time, 'autostart': autostart},
        convert_types=True)

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        output='screen',
        parameters=[configured_params],
        remappings=remappings + [('cmd_vel', 'cmd_vel_nav')])

    smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        name='smoother_server',
        output='screen',
        parameters=[configured_params],
        remappings=remappings)

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[configured_params],
        remappings=remappings)

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[configured_params],
        remappings=remappings)

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[configured_params],
        remappings=remappings)

    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        name='waypoint_follower',
        output='screen',
        parameters=[configured_params],
        remappings=remappings)

    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[configured_params],
        remappings=remappings +
            [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')])

    lifecycle_manager_nav = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'autostart': autostart,
                      'node_names': lifecycle_nodes}])

    # --- 6. RViz ---
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', default_rviz],
        condition=IfCondition(LaunchConfiguration('use_rviz')))

    return LaunchDescription([
        declare_model_arg,
        declare_world_arg,
        declare_rviz_arg,
        declare_slam_arg,
        declare_map_arg,
        declare_params_arg,
        declare_use_sim_time_arg,
        declare_autostart_arg,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        slam_toolbox,
        map_server,
        amcl,
        lifecycle_manager_slam,
        controller_server,
        smoother_server,
        planner_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        lifecycle_manager_nav,
        rviz,
    ])
