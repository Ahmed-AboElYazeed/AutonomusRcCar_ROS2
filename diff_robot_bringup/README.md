# diff_robot_bringup — Commands & Usage

Launch files, controller configs, SLAM config, Nav2 params, Gazebo worlds and
RViz config for the `diff_robot` project. This README is a copy-paste cheat-sheet.

---

## 0. Prerequisites (one-time)

### Install ROS 2 system packages
```bash
sudo apt install -y \
  ros-humble-ros2-control ros-humble-ros2-controllers \
  ros-humble-gazebo-ros2-control ros-humble-robot-localization \
  ros-humble-xacro ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui ros-humble-gazebo-ros-pkgs \
  ros-humble-controller-manager ros-humble-diff-drive-controller \
  ros-humble-joint-state-broadcaster ros-humble-teleop-twist-keyboard \
  ros-humble-slam-toolbox ros-humble-nav2-bringup \
  ros-humble-nav2-* ros-humble-dwb-*
```

### Build the two packages
Your `.bashrc` should already source the workspace. If not:
```bash
echo "source ~/ITI_Files/ROS/ROS_Learning/catKin_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Build:
```bash
cd ~/ITI_Files/ROS/ROS_Learning/catKin_ws
colcon build --symlink-install --packages-select diff_robot_description diff_robot_bringup
```

`--symlink-install` means edits to xacro/launch/config files are picked up
without rebuilding (only Python structural changes need a rebuild).

---

## 1. Kill everything & restart clean

Run this whenever the sim is stuck, controllers won't load, or you changed the
URDF and need a fresh start:

```bash
# Kill all ROS / Gazebo processes
pkill -f gzserver
pkill -f gzclient
pkill -f robot_state_publisher
pkill -f controller_manager
pkill -f rviz
pkill -f teleop_twist
pkill -f spawn_entity
pkill -f joint_state_pub

# Restart the ROS 2 daemon (fixes stale xmlrpc errors)
ros2 daemon stop && sleep 2 && ros2 daemon start
```

---

## 2. URDF / RViz check (no simulation)

Verify the model parses, publishes TF and looks right in RViz — no Gazebo needed:
```bash
ros2 launch diff_robot_bringup rsp.launch.py sim_mode:=false
```

This starts:
- `robot_state_publisher` (publishes `/robot_description` + the static TF tree)
- `joint_state_publisher_gui` (a small window with wheel sliders)
- RViz (with the `diff_robot.rviz` config)

Drag the wheel sliders to confirm the joints spin. Close with `Ctrl+C`.

### Arguments
| Arg | Default | Purpose |
|-----|---------|---------|
| `sim_mode` | `false` | `true`=Gazebo plugins, `false`=ros2_control mock |
| `use_rviz` | `true` | Set `false` to skip RViz |
| `model` | `…/robot.xacro` | Path to the xacro file |

---

## 3. Gazebo simulation + keyboard control

### One-command launch
```bash
ros2 launch diff_robot_bringup gazebo.launch.py
```
This starts: Gazebo → robot spawn → RViz → keyboard teleop (new terminal).

### Two-terminal approach (if the auto-window fails)
```bash
# Terminal 1 — sim (no teleop window)
ros2 launch diff_robot_bringup gazebo.launch.py use_teleop:=false

# Terminal 2 — keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### Gazebo launch arguments
| Arg | Default | Purpose |
|-----|---------|---------|
| `use_rviz` | `true` | Set `false` to skip RViz |
| `use_teleop` | `true` | Set `false` to skip keyboard teleop |
| `use_ekf` | `false` | Set `true` to run `robot_localization` EKF |
| `world` | `…/empty.world` | Gazebo world file |
| `model` | `…/robot.xacro` | Path to the xacro file |

---

## 4. SLAM Mapping (Step 1)

```bash
ros2 launch diff_robot_bringup slam.launch.py
```

This starts: Gazebo → robot spawn → **slam_toolbox (async)** → RViz → teleop.

Drive the robot around the entire area until the map is complete.

### Save the map (in another terminal)
```bash
ros2 run nav2_map_server map_saver_cli -f ~/ITI_Files/ROS/ROS_Learning/Ros_Project/AutonomusRcCar_ROS2/my_map
```

---

## 5. Nav2 Navigation (Step 2)

### Option A: SLAM + Navigation (exploration)
```bash
ros2 launch diff_robot_bringup nav2.launch.py slam:=true
```

Builds a live map while navigating to goals.

### Option B: Navigation on a saved map
```bash
ros2 launch diff_robot_bringup nav2.launch.py \
  slam:=false \
  map:=/home/zee/ITI_Files/ROS/ROS_Learning/Ros_Project/AutonomusRcCar_ROS2/my_map.yaml
```

Loads the saved map and localizes with AMCL.

### Send a navigation goal
```bash
# Via topic (in another terminal)
ros2 topic pub /goal_pose geometry_msgs/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}" \
  --once

# Or click "2D Nav Goal" in RViz
```

---

## 6. Keyboard controls (teleop_twist_keyboard)

| Key | Action |
|-----|--------|
| `i` | Forward |
| `,` | Backward |
| `j` | Turn left |
| `l` | Turn right |
| `k` | Stop |
| `u` | Forward + left |
| `o` | Forward + right |
| `m` | Backward + left |
| `.` | Backward + right |
| `q` / `z` | Increase / decrease max speed |
| `1`–`9` | Speed presets |

---

## 7. Verifying the simulation works

After launching Gazebo, in a **second terminal**:

### Topics should include
```bash
ros2 topic list
# /cmd_vel  /odom  /joint_states  /scan  /sensors/imu/data_raw  /tf  /tf_static
```

### Verify diff_drive is listening
```bash
ros2 topic info /cmd_vel
# Subscription count: 1    (the diff_drive plugin)
```

### Check odometry publishes
```bash
ros2 topic echo /odom --once
```

### Verify TF tree
```bash
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_tools view_frames
```

### Verify SLAM is mapping
```bash
ros2 topic echo /map --once | head -5
# Should show map metadata (resolution, width, height, origin)
```

### Verify Nav2 is working
```bash
# Check lifecycle state (should be "active" after ~5s)
ros2 lifecycle list /controller_server

# Check AMCL pose (localization mode)
ros2 topic echo /amcl_pose --once
```

---

## 8. EKF / robot_localization (optional)

Fuses `/odom` + `/sensors/imu/data_raw`, publishes `/odometry/filtered`.
Disabled by default (broken `libdiagnostic_updater.so` on this system):

```bash
sudo apt install --reinstall ros-humble-robot-localization ros-humble-diagnostic-updater
ros2 launch diff_robot_bringup gazebo.launch.py use_ekf:=true
```

---

## 9. Package layout

```
diff_robot_bringup/
├── config/
│   ├── ekf.yaml                              # robot_localization EKF (sim: Gazebo topics)
│   ├── ekf_real.yaml                         # robot_localization EKF (real: ESP32 topics)
│   ├── slam_toolbox_params.yaml              # SLAM toolbox (mapping mode)
│   ├── slam_toolbox_localization_params.yaml # SLAM toolbox (localization mode)
│   ├── nav2_params.yaml                      # Nav2 (saved-map mode, static_layer + AMCL)
│   └── nav2_slam_params.yaml                 # Nav2 (SLAM mode, obstacle_layer only)
├── launch/
│   ├── rsp.launch.py          # URDF/RViz check (no sim)
│   ├── gazebo.launch.py       # Gazebo + robot + RViz + teleop
│   ├── slam.launch.py         # Gazebo + robot + SLAM + RViz + teleop
│   ├── nav2.launch.py         # Gazebo + robot + SLAM or AMCL + Nav stack + RViz
│   ├── real_robot.launch.py   # Real robot: robot_state_publisher + RPLidar + micro-ROS agent + EKF
│   ├── slam_real.launch.py    # Real robot: SLAM toolbox (run alongside real_robot.launch.py)
│   └── nav2_real.launch.py    # Real robot: SLAM or AMCL + Nav stack (run alongside real_robot.launch.py)
├── rviz/
│   ├── diff_robot.rviz        # Basic: RobotModel, TF, LaserScan, Odometry
│   └── slam.rviz              # SLAM/Nav2: +Map, fixed frame=odom
├── worlds/
│   ├── empty.world            # Ground + 2 obstacles
│   └── slam_test.world        # 12×8m room with walls, pillars, obstacles
├── package.xml
└── CMakeLists.txt
```

There is no `ros2_control` config in this package — the real robot's hardware
interface is `firmware/esp32_low_level_controller` (ESP32 + micro-ROS, see
`README_RPI_DEPLOYMENT.md`), not `ros2_control`/`controller_manager`.

---

## 10. Troubleshooting

| Symptom | Fix |
|---------|-----|
| `Package 'diff_robot_bringup' not found` | Build, then open a **new terminal** or `source …/install/setup.bash` |
| `!rclpy.ok()` / `xmlrpc.client.Fault` | Stale daemon: `ros2 daemon stop && sleep 2 && ros2 daemon start` |
| Robot doesn't move | Wait 10-15s for Gazebo to spawn, check `ros2 topic info /cmd_vel` |
| Robot moves backward | Wheel axis was fixed to `0 0 1` — if reverted, change back |
| `libdiagnostic_updater.so` error | `sudo apt install --reinstall ros-humble-robot-localization ros-humble-diagnostic-updater` |
| `Couldn't parse parameter override rule` | Known `gazebo_ros2_control` bug — sim uses `gazebo_ros_diff_drive` |
| `[amcl] Cannot publish a pose` | AMCL needs initial pose — check `auto_initial_pose` fired |
| `[planner_server] Map is invalid!` | Nav2 activated before map→odom exists — increase TimerAction delay |
| Robot speed is ~40% of commanded | PID/torque too low — increase `max_wheel_torque` and `p_gain` |
| Gazebo world `Error reading end tag` | World XML has issues — check for `--` inside comments |
| `map` frame never appears (localization) | YAML brace mismatch in auto_initial_pose — verify 6× `{` 6× `}` |
