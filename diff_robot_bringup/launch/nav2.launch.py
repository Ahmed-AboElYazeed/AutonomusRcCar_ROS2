import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile, ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    desc_share = get_package_share_directory('diff_robot_description')
    bringup_share = get_package_share_directory('diff_robot_bringup')
    gazebo_ros_share = get_package_share_directory('gazebo_ros')

    default_model = os.path.join(desc_share, 'urdf', 'robot.xacro')
    default_world = os.path.join(bringup_share, 'worlds', 'slam_test.world')
    default_rviz = os.path.join(bringup_share, 'rviz', 'slam.rviz')
    nav2_params = os.path.join(bringup_share, 'config', 'nav2_params.yaml')
    nav2_slam_params = os.path.join(bringup_share, 'config', 'nav2_slam_params.yaml')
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
    declare_slam_params_arg = DeclareLaunchArgument('slam_params_file', default_value=slam_params)
    declare_use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='true')
    declare_autostart_arg = DeclareLaunchArgument('autostart', default_value='true')
    declare_teleop_arg = DeclareLaunchArgument('use_teleop', default_value='true',
        description='Launch keyboard teleop in a gnome-terminal window')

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
        parameters=[LaunchConfiguration('slam_params_file'), {'use_sim_time': use_sim_time}],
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

    # Auto-set initial pose for AMCL so the map->odom transform appears
    # without requiring the user to click "2D Pose Estimate" in RViz.
    # The robot spawns at (0, 0) in Gazebo, so we set initial pose there.
    auto_initial_pose = TimerAction(
        period=3.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'ros2', 'topic', 'pub', '--once', '/initialpose',
                    'geometry_msgs/PoseWithCovarianceStamped',
                    '{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}}'
                ]),
        ],
        condition=UnlessCondition(slam))

    # --- 5. Navigation stack ---
    # Select params file based on slam mode:
    #   slam:=true  -> nav2_slam_params.yaml (no static_layer, uses live obstacles)
    #   slam:=false -> nav2_params.yaml      (uses static_layer from saved map)
    nav2_active_params = PythonExpression([
        "'", nav2_slam_params, "' if 'true' == '",
        slam, "' else '", nav2_params, "'"
    ])

    param_substitutions = {
        'use_sim_time': use_sim_time,
        'autostart': autostart}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=nav2_active_params,
            root_key='',
            param_rewrites=param_substitutions,
            convert_types=True),
        allow_substs=True)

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

    # Delay Nav2 lifecycle activation so slam_toolbox / AMCL can publish
    # the map frame first. Without this delay the costmaps immediately
    # demand the map->odom transform which doesn't exist yet.
    delayed_nav = TimerAction(
        period=5.0,
        actions=[lifecycle_manager_nav])

    # --- 6. Keyboard teleop ---
    teleop = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        prefix='gnome-terminal --title="Teleop" --wait -- ',
        condition=IfCondition(LaunchConfiguration('use_teleop')))

    # --- 7. RViz ---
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
        declare_slam_params_arg,
        declare_use_sim_time_arg,
        declare_autostart_arg,
        declare_teleop_arg,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        slam_toolbox,
        map_server,
        amcl,
        lifecycle_manager_slam,
        auto_initial_pose,
        controller_server,
        smoother_server,
        planner_server,
        behavior_server,
        bt_navigator,
        waypoint_follower,
        velocity_smoother,
        delayed_nav,
        teleop,
        rviz,
    ])
