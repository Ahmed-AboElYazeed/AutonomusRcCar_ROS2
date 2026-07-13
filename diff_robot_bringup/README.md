# diff_robot_bringup — Commands & Usage

Launch files, controller configs, EKF config, Gazebo worlds and RViz config for
the `diff_robot` project. This README is a copy-paste cheat-sheet.

---

## 0. Prerequisites (one-time)

### Install ROS 2 packages
```bash
sudo apt install -y \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-gazebo-ros2-control \
  ros-humble-robot-localization \
  ros-humble-xacro \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-controller-manager \
  ros-humble-diff-drive-controller \
  ros-humble-joint-state-broadcaster \
  ros-humble-teleop-twist-keyboard
```

### Build the two packages
Your `.bashrc` already sources `catKin_ws/install/setup.bash`, so symlink the
two packages into that workspace and build:
```bash
ln -sfn ~/ITI_Files/ROS/ROS_Learning/Ros_Project/diff_robot_description  ~/ITI_Files/ROS/ROS_Learning/catKin_ws/src/diff_robot_description
ln -sfn ~/ITI_Files/ROS/ROS_Learning/Ros_Project/diff_robot_bringup     ~/ITI_Files/ROS/ROS_Learning/catKin_ws/src/diff_robot_bringup

cd ~/ITI_Files/ROS/ROS_Learning/catKin_ws
colcon build --symlink-install --packages-select diff_robot_description diff_robot_bringup
```
`--symlink-install` means edits to xacro/launch/config files are picked up
without rebuilding (only Python structural changes need a rebuild).

Open a **new terminal** (or re-source) after building so the workspace updates:
```bash
source ~/ITI_Files/ROS/ROS_Learning/catKin_ws/install/setup.bash
```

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
ros2 daemon stop
sleep 2
ros2 daemon start
```

---

## 2. URDF / RViz check (no simulation)

Verify the model parses, publishes TF and looks right in RViz — no Gazebo
needed:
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
| `sim_mode` | `false` | `true`=Gazebo plugins in the URDF, `false`=ros2_control mock |
| `use_rviz` | `true` | Set `false` to skip RViz |
| `model` | `…/robot.xacro` | Path to the xacro file |

---

## 3. Gazebo simulation + keyboard control (main usage)

### 3a. One-command launch (auto-opens teleop window)
```bash
ros2 launch diff_robot_bringup gazebo.launch.py
```
This starts:
- Gazebo Classic (gzserver + gzclient) with the test world
- `robot_state_publisher`
- `spawn_entity.py` (spawns the robot in Gazebo)
- RViz
- **Keyboard teleop** in a new Gnome Terminal window

### 3b. Two-terminal approach (if the auto-window fails)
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
| `use_teleop` | `true` | Set `false` to skip the keyboard teleop window |
| `use_ekf` | `false` | Set `true` to run `robot_localization` EKF (see §5) |
| `world` | `…/empty.world` | Gazebo world file |
| `model` | `…/robot.xacro` | Path to the xacro file |

---

## 4. Keyboard controls (teleop_twist_keyboard)

The teleop node must have keyboard focus (click the teleop terminal window).

| Key | Action |
|-----|--------|
| `i` | Forward |
| `,` | Backward |
| `j` | Turn left |
| `l` | Turn right |
| `k` | Stop |
| `u` | Forward + left (curve) |
| `o` | Forward + right (curve) |
| `m` | Backward + left (curve) |
| `.` | Backward + right (curve) |
| `q` | Increase max speed |
| `z` | Decrease max speed |
| `1`–`9` | Speed presets |

### Manually publish a velocity (no keyboard)
```bash
# Drive forward at 0.15 m/s for 3 seconds
ros2 topic pub /cmd_vel geometry_msgs/Twist \
  '{linear: {x: 0.15}, angular: {z: 0.0}}' --rate 10

# Stop
ros2 topic pub /cmd_vel geometry_msgs/Twist \
  '{linear: {x: 0.0}, angular: {z: 0.0}}' --once
```

---

## 5. Verifying the simulation works

After launching Gazebo, in a **second terminal**:

### Check the robot spawned and plugins loaded
```bash
ros2 topic list
# Should include: /cmd_vel  /odom  /joint_states  /scan  /sensors/imu/data_raw  /tf  /tf_static
```

### Verify /cmd_vel has a subscriber (diff_drive is listening)
```bash
ros2 topic info /cmd_vel
# Type: geometry_msgs/msg/Twist
# Publisher count: 0
# Subscription count: 1      ← this is the diff_drive plugin
```

### Verify /odom is being published
```bash
ros2 topic info /odom
# Publisher count: 1

ros2 topic echo /odom --once
# Should show a nav_msgs/Odometry message
```

### Verify the TF tree (odom → base_footprint → base_link → …)
```bash
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_tools view_frames     # generates frames_*.pdf
```

### Check odometry updates when you drive
```bash
ros2 topic echo /odom   # keep running, then press 'i' in the teleop window
# The pose.x should increase when moving forward
```

---

## 6. EKF / robot_localization (optional)

The EKF fuses `/odom` + `/sensors/imu/data_raw` and publishes a filtered
`odom → base_footprint` TF. It is **disabled by default** because
`robot_localization` has a broken `libdiagnostic_updater.so` on this system.

### Fix the missing library first
```bash
sudo apt install --reinstall ros-humble-robot-localization ros-humble-diagnostic-updater
```

### Launch with EKF
```bash
ros2 launch diff_robot_bringup gazebo.launch.py use_ekf:=true
```

### Verify
```bash
ros2 topic echo /odometry/filtered --once
ros2 run tf2_ros tf2_echo odom base_footprint   # should be published by EKF now
```

---

## 7. Inspecting / debugging controllers

The Gazebo sim uses `gazebo_ros_diff_drive` (a Gazebo plugin), **not**
`ros2_control`, so there is no `controller_manager`. These commands are only
relevant when `sim_mode:=false` (real/mock `ros2_control`):

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 control load_controller --set-state active diff_drive_controller
ros2 control load_controller --set-state active joint_state_broadcaster
```

---

## 8. Package layout

```
diff_robot_bringup/
├── config/
│   ├── my_controllers.yaml          # diff_drive_controller + joint_state_broadcaster
│   ├── gaz_ros2_ctl_use_sim.yaml    # use_sim_time for controller_manager
│   └── ekf.yaml                     # robot_localization EKF config
├── launch/
│   ├── rsp.launch.py                # URDF/RViz check (no sim)
│   └── gazebo.launch.py            # Full Gazebo sim + teleop + RViz
├── rviz/
│   └── diff_robot.rviz              # RViz config (RobotModel, TF, LaserScan, Odometry)
├── worlds/
│   └── empty.world                  # Gazebo world with ground + 2 obstacles
├── package.xml
└── CMakeLists.txt
```

---

## 9. Troubleshooting

| Symptom | Fix |
|---------|-----|
| `Package 'diff_robot_bringup' not found` | Build the packages (§0), then open a **new terminal** or `source …/install/setup.bash` |
| `!rclpy.ok()` / `xmlrpc.client.Fault` | Stale daemon: `ros2 daemon stop && ros2 daemon start` |
| Robot doesn't move | Wait 10-15s for Gazebo to fully spawn, then check `ros2 topic info /cmd_vel` has 1 subscriber |
| Robot moves backward | Wheel axis was fixed to `0 0 1` — if you reverted it, change back |
| `libdiagnostic_updater.so: cannot open shared object file` | `sudo apt install --reinstall ros-humble-robot-localization ros-humble-diagnostic-updater` (EKF only) |
| Gazebo world `Error reading end tag` | World file has invalid XML — check for `--` inside comments or unclosed tags |
| ` Couldn't parse parameter override rule: '--param robot_description'` | Known `gazebo_ros2_control` bug — the sim now uses `gazebo_ros_diff_drive` instead |
