# Step 1 — SLAM Toolbox (Mapping)

## What this step covers

- Fix the robot's speed tracking (was 0.21 m/s when commanded 0.5 m/s)
- Tune the RPLidar A2M8 sensor parameters
- Set up `slam_toolbox` for online mapping
- Save generated maps

---

## Files changed / created

| File | Change |
|------|--------|
| `diff_robot_description/urdf/robot_control.xacro` | Added PID gains, increased `max_wheel_torque` |
| `diff_robot_description/urdf/solidworks_gen.xacro` | Reduced wheel joint friction from 2.0 -> 0.1 |
| `diff_robot_description/urdf/sensors.xacro` | A2M8 params: 400 samples, 0.15-12m range, raised lidar Z to 0.13 |
| `diff_robot_bringup/config/slam_toolbox_params.yaml` | SLAM Toolbox config (mapping mode) |
| `diff_robot_bringup/config/slam_toolbox_localization_params.yaml` | SLAM Toolbox config (localization mode on saved map) |
| `diff_robot_bringup/launch/slam.launch.py` | Launch file: Gazebo + robot + SLAM + RViz + teleop |
| `diff_robot_bringup/rviz/slam.rviz` | RViz config with Map display (fixed frame: `odom`) |
| `diff_robot_bringup/worlds/slam_test.world` | Test world: 12x8m room with interior walls, pillars, obstacles |

---

## Speed fix details

**Root cause**: Wheel joints had `friction=2.0` N·m but the Gazebo diff drive plugin only allowed `max_wheel_torque=1.0` N·m, with default PID gains (`P=1.0, I=0`). The torque limit couldn't overcome the joint friction.

**Fixes** (three files):

### 1. `solidworks_gen.xacro` — joint friction
```
left_wheel_joint:  friction 2.0  -> 0.1
right_wheel_joint: friction 2.0 -> 0.1
```

### 2. `robot_control.xacro` — torque + PID
```
max_wheel_torque:      1.0 -> 5.0    (N·m)
p_gain:                (none) -> 50.0
i_gain:                (none) -> 0.1
d_gain:                (none) -> 0.0
i_min / i_max:         (none) -> -2.0 / 2.0
```

**How to tune further**: If the robot still lags or oscillates:
- **Overshoot / jerky motion**: lower `p_gain` (try 20-30), lower `i_gain` (try 0.05)
- **Sluggish / still lags**: raise `p_gain` (try 80-100), raise `max_wheel_torque` (try 8.0)
- **Oscillates at steady speed**: lower `i_gain` or set to 0.0

### 3. `sensors.xacro` — Lidar height
```
lidar_joint origin z: 0.0964 -> 0.13
```
Actual scan height above ground = 0.0589 (base_footprint→chassis) + 0.13 = **0.189 m (~19 cm)**.

**To change lidar height**: Edit `sensors.xacro:94`:
```xml
<origin xyz="0.0990647710242247 0 0.13" rpy="0 0 0"/>
                                         ↑ change this Z value (meters)
```

---

## RPLidar A2M8 parameters

Updated in `sensors.xacro` to match the real sensor:

| Parameter | Before | After | A2M8 spec |
|-----------|--------|-------|-----------|
| `samples` | 360 | 400 | 4000 Hz / 10 Hz = 400/rotation |
| `min` range | 0.2 m | 0.15 m | 0.15 m minimum |
| `max` range | 12.0 m | 12.0 m | 12 m (indoor) |
| `resolution` | (none) | 1 | 1° angular resolution |
| Angles | ±3.14 rad | ±3.14159 rad | Full 360° |

---

## SLAM Toolbox config — key tuning parameters

File: `config/slam_toolbox_params.yaml`

| Parameter | Default | Description |
|-----------|---------|-------------|
| `resolution` | 0.05 | Map resolution in meters/pixel (smaller = finer but more RAM) |
| `map_update_interval` | 2.0 | Seconds between map rebuilds (higher = less CPU) |
| `minimum_travel_distance` | 0.5 | Meters before adding a new scan to the map |
| `minimum_travel_heading` | 0.5 | Radians before adding a new scan |
| `scan_buffer_size` | 10 | Number of recent scans kept for loop closure |
| `throttle_scans` | 1 | Process every Nth scan (2 = skip every other scan) |
| `do_loop_closing` | true | Enable loop closure detection |
| `loop_search_maximum_distance` | 3.0 | Max distance to search for loop closures |

### For RPi5 optimization

When deploying on the Raspberry Pi 5, adjust these to reduce CPU load:

```yaml
# slam_toolbox_params.yaml (Pi-optimized overrides)
map_update_interval: 5.0        # 2.0 -> 5.0 (less frequent map rebuilds)
throttle_scans: 2               # Process every other scan
scan_buffer_size: 5             # Smaller buffer
resolution: 0.1                 # Coarser map if RAM is tight (default 0.05)
enable_interactive_mode: false  # Disable RViz interactive viz
```

Also set `ulimit -s unlimited` before launching on the Pi to prevent stack crashes.

---

## Commands

### On development PC (simulation)

```bash
# Source ROS 2 and workspace
source /opt/ros/humble/setup.bash
source ~/ITI_Files/ROS/ROS_Learning/catKin_ws/install/setup.bash

# Build
cd ~/ITI_Files/ROS/ROS_Learning/catKin_ws
colcon build --symlink-install --packages-select diff_robot_description diff_robot_bringup

# Launch SLAM mapping
ros2 launch diff_robot_bringup slam.launch.py

# In the teleop terminal that opens, drive the robot around the whole area

# Save the map (in another terminal)
ros2 run nav2_map_server map_saver_cli -f ~/ITI_Files/ROS/ROS_Learning/Ros_Project/AutonomusRcCar_ROS2/my_map
```

### On Raspberry Pi 5 (real robot)

```bash
# Source workspace
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ulimit -s unlimited

# Make sure slam_toolbox is installed
sudo apt install ros-humble-slam-toolbox

# Launch SLAM (no Gazebo, no RViz on Pi)
ros2 launch diff_robot_bringup slam.launch.py use_sim_time:=false use_rviz:=false

# Save the map
ros2 run nav2_map_server map_saver_cli -f ~/my_map
```

### Testing speed fix

```bash
# After launching, check actual vs commanded speed:
ros2 topic echo /odom --once | grep "linear.x"
ros2 topic echo /cmd_vel --once | grep "x:"

# The odometry linear.x should now closely track the cmd_vel x value
```
