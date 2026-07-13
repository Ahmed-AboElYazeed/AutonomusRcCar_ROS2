# Deploying on Raspberry Pi 5 (Real Robot)

This guide covers copying the entire `AutonomusRcCar_ROS2` project from your
development PC to the Raspberry Pi 5, building it, optimizing for the Pi's
limited CPU, and running on the real robot (no Gazebo).

---

## 1. Prerequisites — RPi5 Setup

### 1a. Install Ubuntu 24.04 LTS (Noble) or 22.04 (Jammy)

The RPi5 supports 64-bit ARM. Use the official Raspberry Pi Imager to flash:
- Ubuntu 24.04 LTS (Noble) — preferred for RPi5 support
- Ubuntu 22.04 LTS (Jammy) — works with ROS 2 Humble

### 1b. Install ROS 2 Humble

On Ubuntu 24.04 (Noble), install from the ROS 2 apt repository:

```bash
# Add ROS 2 repository
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install ROS 2 Humble Desktop (includes rviz2, but you may skip it on Pi)
sudo apt update
sudo apt install ros-humble-desktop
```

> If you're on Ubuntu 24.04 (Noble), ROS 2 Humble packages may not be available
> through the official repo. In that case, use Docker or install from source.
> Alternatively, stick with Ubuntu 22.04 (Jammy) for native apt support.

### 1c. Install build tools and dependencies

```bash
# Build tools
sudo apt install python3-colcon-common-extensions python3-rosdep

# Install all ROS 2 packages needed by the project
sudo apt install ros-humble-xacro ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher ros-humble-teleop-twist-keyboard \
  ros-humble-slam-toolbox ros-humble-nav2-bringup ros-humble-nav2-* \
  ros-humble-dwb-* ros-humble-robot-localization ros-humble-ros2-control \
  ros-humble-ros2-controllers ros-humble-diff-drive-controller \
  ros-humble-joint-state-broadcaster ros-humble-controller-manager \
  ros-humble-robot-localization
```

### 1d. Create the workspace

```bash
mkdir -p ~/ros2_ws/src
```

### 1e. Source ROS 2 permanently

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## 2. Copy the Project to the Raspberry Pi

### Option A: Direct git clone (recommended)

If the Pi has internet access:
```bash
cd ~/ros2_ws/src
git clone <your-repo-url> AutonomusRcCar_ROS2
```

### Option B: Copy over SSH (no internet on Pi)

On your **development PC**:
```bash
# Tar the project (from the workspace root, not catKin_ws)
cd ~/ITI_Files/ROS/ROS_Learning/Ros_Project
tar czf diff_robot_project.tar.gz AutonomusRcCar_ROS2

# Copy to the Pi (replace with your Pi's IP)
scp diff_robot_project.tar.gz pi@192.168.1.100:~/
```

On the **Raspberry Pi**:
```bash
cd ~/ros2_ws/src
tar xzf ~/diff_robot_project.tar.gz
```

### Option C: USB drive / SD card

Copy the files via USB drive or by moving the SD card to your PC.

---

## 3. Build on the Raspberry Pi

### Remove Gazebo simulation — not needed on the real robot

Gazebo has many dependencies and is heavy. Since the real robot has no
simulation, you can skip it. If you want to minimize build size, edit
`diff_robot_bringup/package.xml` to remove `gazebo_ros`, `gazebo_ros2_control`,
etc. (they're only needed for `sim_mode:=true`).

### Build the project

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select diff_robot_description diff_robot_bringup
```

> If you also removed the Gazebo packages from the launch files, you may need
> to create a simplified launch that skips Gazebo. See §8.

### Expected build time

On an RPi5 with 8GB RAM: **~2-5 minutes**.
On an RPi5 with 4GB RAM: **~5-10 minutes** (consider using `--parallel-workers 1`).

---

## 4. Optimize Parameters for Pi5

### SLAM Toolbox

Edit `diff_robot_bringup/config/slam_toolbox_params.yaml`:

```yaml
map_update_interval: 5.0        # 2.0 -> 5.0 (less CPU)
throttle_scans: 2               # Process every other scan
scan_buffer_size: 5             # Smaller buffer saves RAM
resolution: 0.1                 # Coarser map (0.05 -> 0.1) if RAM is tight
enable_interactive_mode: false  # No interactive viz on Pi
```

### Nav2

Edit `diff_robot_bringup/config/nav2_params.yaml`:

```yaml
local_costmap:
  update_frequency: 2.0         # 5.0 -> 2.0
  resolution: 0.1               # 0.05 -> 0.1

global_costmap:
  update_frequency: 0.5         # 1.0 -> 0.5
  resolution: 0.1

controller_server:
  controller_frequency: 10.0    # 20.0 -> 10.0
  FollowPath:
    vx_samples: 10              # 20 -> 10
    vtheta_samples: 10          # 20 -> 10
    sim_time: 1.0               # 1.7 -> 1.0

planner_server:
  expected_planner_frequency: 10.0  # 20.0 -> 10.0

velocity_smoother:
  smoothing_frequency: 10.0     # 20.0 -> 10.0
```

### System-level

```bash
# Prevent stack crashes from slam_toolbox
echo "ulimit -s unlimited" >> ~/.bashrc

# Optional: disable GUI services to free CPU
sudo systemctl set-default multi-user.target  # no graphical desktop
# Reboot to apply. Type 'startx' if you need the GUI temporarily.
```

---

## 5. Running on the Real Robot

### 5a. Check hardware connections

| Hardware | Pi connection | Expected topic |
|----------|--------------|----------------|
| RPLidar A2M8 | USB (UART) | `/scan` |
| ESP32 low-level | USB (UART) or Wi-Fi | `/cmd_vel` → ESP32, ESP32 → `/odom` |
| IMU (if separate) | I2C / SPI | `/sensors/imu/data_raw` |

### 5b. Start the sensor drivers

```bash
# RPLidar A2M8 driver
ros2 run rplidar_ros rplidar_composition --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p serial_baudrate:=115200 \
  -p frame_id:=lidar_link \
  -p angle_compensate:=true \
  -p scan_mode:=Standard

# ESP32 robot driver (provides /odom, /joint_states, handles /cmd_vel)
# This depends on your ESP32 firmware. Example:
ros2 run esp32_ros esp32_node --ros-args \
  -p serial_port:=/dev/ttyACM0 \
  -p baudrate:=115200
```

### 5c. Launch SLAM mapping

```bash
# On the Pi (no Gazebo, no RViz unless you have a display)
ulimit -s unlimited
ros2 launch diff_robot_bringup slam.launch.py use_sim_time:=false use_rviz:=false

# Drive the robot around using teleop (in another terminal)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 5d. Save the map

```bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/AutonomusRcCar_ROS2/my_map
```

### 5e. Run navigation on the saved map

```bash
# Option 1: Use the project's combined launch (if you made a Pi-specific version)
ros2 launch diff_robot_bringup nav2.launch.py \
  slam:=false \
  map:=/home/pi/ros2_ws/src/AutonomusRcCar_ROS2/my_map.yaml \
  use_sim_time:=false

# Option 2: Use the standard Nav2 bringup separately
ros2 launch nav2_bringup localization_launch.py \
  map:=/home/pi/my_map.yaml \
  params_file:=/home/pi/ros2_ws/install/diff_robot_bringup/share/diff_robot_bringup/config/nav2_params.yaml \
  use_sim_time:=false

ros2 launch nav2_bringup navigation_launch.py \
  params_file:=/home/pi/ros2_ws/install/diff_robot_bringup/share/diff_robot_bringup/config/nav2_params.yaml \
  use_sim_time:=false
```

---

## 6. Creating a Pi-Specific Launch File

The existing `nav2.launch.py` assumes Gazebo. For the Pi, create
`diff_robot_bringup/launch/pi_nav2.launch.py` that skips Gazebo:

```python
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

def generate_launch_description():
    bringup_share = get_package_share_directory('diff_robot_bringup')
    nav2_params = os.path.join(bringup_share, 'config', 'nav2_params.yaml')
    map_yaml = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    lifecycle_nodes = [
        'controller_server', 'smoother_server', 'planner_server',
        'behavior_server', 'bt_navigator', 'waypoint_follower',
        'velocity_smoother',
    ]

    param_substitutions = {'use_sim_time': use_sim_time, 'autostart': autostart}
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=nav2_params, root_key='',
            param_rewrites=param_substitutions, convert_types=True),
        allow_substs=True)

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    map_server = Node(
        package='nav2_map_server', executable='map_server',
        name='map_server', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'yaml_filename': map_yaml}],
        remappings=remappings)

    amcl = Node(
        package='nav2_amcl', executable='amcl', name='amcl',
        output='screen', parameters=[nav2_params, {'use_sim_time': use_sim_time}],
        remappings=remappings)

    lifecycle_manager_slam = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_localization', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'autostart': autostart,
                      'node_names': ['map_server', 'amcl']}])

    auto_initial_pose = TimerAction(period=3.0, actions=[
        ExecuteProcess(cmd=[
            'ros2', 'topic', 'pub', '--once', '/initialpose',
            'geometry_msgs/PoseWithCovarianceStamped',
            '{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}, covariance: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}'
        ])
    ])

    nodes = [map_server, amcl, lifecycle_manager_slam, auto_initial_pose]
    for pkg, exec_name, name in [
        ('nav2_controller', 'controller_server', 'controller_server'),
        ('nav2_smoother', 'smoother_server', 'smoother_server'),
        ('nav2_planner', 'planner_server', 'planner_server'),
        ('nav2_behaviors', 'behavior_server', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        ('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower'),
        ('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother'),
    ]:
        nodes.append(Node(
            package=pkg, executable=exec_name, name=name,
            output='screen', parameters=[configured_params],
            remappings=remappings))

    lifecycle_manager_nav = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'autostart': autostart,
                      'node_names': lifecycle_nodes}])

    delayed_nav = TimerAction(period=5.0, actions=[lifecycle_manager_nav])
    nodes.append(delayed_nav)

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
    ] + nodes)
```

Build it:
```bash
cd ~/ros2_ws && colcon build --packages-select diff_robot_bringup
```

Run it:
```bash
ros2 launch diff_robot_bringup pi_nav2.launch.py \
  map:=/home/pi/my_map.yaml
```

---

## 7. Hardware Interface (ESP32 → Pi)

The low-level controller (ESP32-S3) communicates with the Pi over serial
(UART via USB). The communication protocol:

```
Pi → ESP32:  /cmd_vel (geometry_msgs/Twist, subscribed by ESP32)
ESP32 → Pi:  /odom (nav_msgs/Odometry, with wheel encoder velocities)
ESP32 → Pi:  /joint_states (sensor_msgs/JointState, wheel positions)
ESP32 → Pi:  /sensors/imu/data_raw (sensor_msgs/Imu, if IMU on ESP32)
```

To implement this, write a `ros2_control` hardware interface plugin for the
ESP32. The mock in `robot_control.xacro` (`sim_mode:=false` → `GenericSystem`)
can be replaced with your custom plugin:

```cpp
// Replace in robot_control.xacro:
//   <plugin>mock_components/GenericSystem</plugin>
// with:
//   <plugin>esp32_hardware/ESP32System</plugin>
```

The plugin should:
1. Read `cmd_vel` from the `velocity` command interfaces
2. Send velocity commands to the ESP32 over serial
3. Read encoder ticks from the ESP32 over serial
4. Compute and publish `/odom` from the encoder data
5. Publish `/joint_states` with the wheel positions

---

## 8. Troubleshooting on the Pi

### `[slam_toolbox] Stack overflow / segfault`

**Fix**: `ulimit -s unlimited` before launching. Add to `~/.bashrc`.

### `[amcl] Cannot publish a pose. Please set the initial pose...`

**Fix**: The `auto_initial_pose` TimerAction may fire before AMCL has subscribed
to `/initialpose`. Check if the topic has subscribers after 3s:
```bash
ros2 topic info /initialpose
```
If no subscribers, increase the TimerAction `period` (e.g., 5.0) or add `--wait`
to the `ros2 topic pub` command.

### Robot doesn't move when commanding a goal

- Check `/cmd_vel` is being published: `ros2 topic echo /cmd_vel`
- Check the ESP32 is receiving commands (serial monitor)
- Check `ros2 lifecycle list /controller_server` — must be "active"
- Check `ros2 topic info /cmd_vel` — must have 1+ subscriber (the ESP32)

### High CPU from Nav2

- Reduce update frequencies (see §4)
- Disable RViz (`use_rviz:=false`)
- Consider running without visualization (check topics via CLI only)
- Use `ros2 topic hz /scan` to see lidar rate — if >10 Hz, throttle it

### `[planner_server] Map is invalid! No map received`

AMCL needs time to publish `map→odom` after receiving the initial pose.
If the Nav2 lifecycle manager activates too soon, the costmaps time out.

**Fix**: Increase `delayed_nav` period from 5.0 to 7.0 or 10.0.

### Map origin is wrong / robot appears outside the map

The initial pose guess `(x=0, y=0, z=0)` may not match where the robot
actually is in the map frame. If the robot starts at a different position
(e.g., from the saved map's origin), publish a corrected initial pose:

```bash
ros2 topic pub --once /initialpose geometry_msgs/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {position: {x: -5.0, y: -3.0, z: 0.0}, orientation: {w: 1.0}}, covariance: [0.25, ...]}}'
```
