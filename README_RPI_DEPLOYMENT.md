# Deploying on Raspberry Pi 4 (Real Robot)

This guide covers copying the `AutonomusRcCar_ROS2` project from your
development PC to the Raspberry Pi 4, building it, and running the real
robot (no Gazebo). The real-hardware bring-up uses:

- **RPLidar A2M8** wired directly to the Pi's GPIO UART (no USB adapter).
- **ESP32-S3** (`firmware/esp32_low_level_controller`) as the low-level
  hardware interface — it talks micro-ROS over its native USB-CDC port
  (a USB-C cable to any Pi USB port), publishing `/odom` + `/imu/data` and
  subscribing `/cmd_vel` directly. There is **no `ros2_control` on the real
  robot** — the ESP32 already is the hardware interface.
- `diff_robot_bringup/launch/real_robot.launch.py` /
  `slam_real.launch.py` / `nav2_real.launch.py` as the real-hardware
  equivalents of `gazebo.launch.py` / `slam.launch.py` / `nav2.launch.py`.

---

## 1. Prerequisites — RPi4 Setup

### 1a. Install Ubuntu 24.04 LTS (Noble)

Use the official Raspberry Pi Imager to flash **Ubuntu 24.04 LTS (Noble)** —
this is the release ROS 2 **Jazzy** targets.

### 1b. Install ROS 2 Jazzy

```bash
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install ros-jazzy-desktop
```

### 1c. Install build tools and dependencies

```bash
sudo apt install python3-colcon-common-extensions python3-rosdep

sudo apt install ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-slam-toolbox ros-jazzy-nav2-bringup ros-jazzy-nav2-* \
  ros-jazzy-dwb-* ros-jazzy-robot-localization \
  ros-jazzy-rplidar-ros ros-jazzy-micro-ros-agent
```

> **`ros-jazzy-micro-ros-agent` may not be available via apt** — micro-ROS
> packaging sometimes lags core ROS 2 releases. Check first:
> ```bash
> apt list -a ros-jazzy-micro-ros-agent
> ros2 pkg list | grep micro_ros_agent
> ```
> If it's missing, build it from source instead:
> ```bash
> mkdir -p ~/microros_ws/src && cd ~/microros_ws
> git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
> sudo apt install -y python3-vcstool python3-rosdep
> rosdep update && rosdep install --from-paths src --ignore-src -y
> colcon build
> source install/setup.bash
> ros2 run micro_ros_setup create_agent_ws.sh
> ros2 run micro_ros_setup build_agent.sh
> source install/setup.bash
> ```
> Then either `source ~/microros_ws/install/setup.bash` in `~/.bashrc`
> alongside the workspace sourcing below, or copy the built `micro_ros_agent`
> package into your main workspace.

Do **not** try to install `gazebo_ros`/classic Gazebo on the Pi — Jazzy
pairs with the new Gazebo (Harmonic) via `ros_gz`, not classic Gazebo, and
the real robot doesn't need simulation packages anyway. `real_robot.launch.py`
never references them; leave that dependency unmet on the Pi.

### 1d. Create the workspace

```bash
mkdir -p ~/ros2_ws/src
```

### 1e. Source ROS 2 permanently

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## 2. Copy the Project to the Raspberry Pi

### Option A: Direct git clone (recommended)
```bash
cd ~/ros2_ws/src
git clone <your-repo-url> AutonomusRcCar_ROS2
```

### Option B: Copy over SSH (no internet on Pi)
On your **development PC**:
```bash
cd ~/ROS2_Course
tar czf diff_robot_project.tar.gz AutonomusRcCar_ROS2
scp diff_robot_project.tar.gz <user>@<pi-ip>:~/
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

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select diff_robot_description diff_robot_bringup
```

`gazebo_ros` stays listed in `diff_robot_bringup/package.xml` for the dev-PC
sim workflow — it's an `exec_depend`, so `colcon build` doesn't require it to
actually be installed. You just won't be able to run `gazebo.launch.py` on
the Pi, which is expected.

### Expected build time
RPi4 (4GB/8GB RAM): roughly 3-8 minutes for these two packages.

---

## 4. Hardware wiring

### 4a. RPLidar A2M8 (direct GPIO UART, no USB adapter)

| Lidar wire | Signal | Pi4 pin |
|---|---|---|
| Red | VCC (5V) | Pin 2 or 4 |
| Black | GND | Pin 6/9/14/20/25/30/34/39 |
| Yellow | TX | Pin 10 = GPIO15/RXD |
| Green | RX | Pin 8 = GPIO14/TXD |
| Blue | MOTOCTL | 3.3V (pin 1/17) to start; PWM-tune later if needed |

Free the hardware UART from Bluetooth (Ubuntu doesn't have `raspi-config`,
edit the boot files directly):
```bash
# /boot/firmware/config.txt - add:
dtoverlay=disable-bt

# /boot/firmware/cmdline.txt - remove any console=serial0,115200 or
# console=ttyAMA0,115200 token (leave the rest of the line untouched)

sudo systemctl disable --now hciuart.service 2>/dev/null
sudo systemctl disable --now serial-getty@ttyAMA0.service 2>/dev/null
sudo reboot
```
After reboot: `ls -l /dev/ttyAMA0` should exist, and
`sudo usermod -aG dialout $USER` (log out/in) so you don't need `sudo` to
open it.

### 4b. ESP32-S3 (micro-ROS over native USB-CDC)

Just plug the ESP32's USB-C cable into any Pi USB port. The firmware
(`firmware/esp32_low_level_controller`, Arduino + `micro_ros_arduino`
"jazzy" release, `set_microros_transports()`, fixed 115200 baud) already uses
its native USB peripheral, not the flashing/console UART, and not a GPIO
UART — no wiring conflict with the lidar's GPIO14/15.

**Confirm the actual device name before hardcoding it anywhere** — it's
usually `/dev/ttyACM0` (native USB-CDC), but confirm with:
```bash
ls /dev/tty*        # before plugging in
# plug in the ESP32
ls /dev/tty*        # after - the new entry is your port
```

---

## 5. Running on the Real Robot

### 5a. Bring up the base robot (lidar + ESP32 link + EKF)
```bash
ros2 launch diff_robot_bringup real_robot.launch.py use_rviz:=false
```
This starts `robot_state_publisher` (`sim_mode:=false`), the RPLidar node
(`/dev/ttyAMA0`), the micro-ROS agent (`/dev/ttyACM0` by default — override
with `micro_ros_port:=` if yours differs), and EKF (`ekf_real.yaml`, fusing
`/odom` + `/imu/data`, publishing `odom→base_footprint` TF — **this is not
optional on real hardware**: the ESP32 firmware never broadcasts a tf2
transform itself, so without EKF running there is no `odom→base_footprint`
transform at all and Nav2/costmaps won't work).

Verify:
```bash
ros2 topic list
# expect: /scan  /odom  /imu/data  /safety_stop_active  /cmd_vel  /odometry/filtered  /tf  /tf_static
ros2 run tf2_ros tf2_echo odom base_footprint   # should resolve
```

Drive it manually to sanity-check before anything autonomous:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Place an obstacle inside the ultrasonic safety distance and confirm
`/safety_stop_active` flips to `true` and the robot stops, independent of
whatever `/cmd_vel` is being commanded.

### 5b. SLAM mapping
```bash
ros2 launch diff_robot_bringup real_robot.launch.py use_rviz:=false
# in another terminal:
ros2 launch diff_robot_bringup slam_real.launch.py
# in a third terminal, drive it around:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Save the map:
```bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/AutonomusRcCar_ROS2/my_map
```

### 5c. Navigation on a saved map
```bash
ros2 launch diff_robot_bringup real_robot.launch.py use_rviz:=false
ros2 launch diff_robot_bringup nav2_real.launch.py \
  slam:=false \
  map:=/home/pi/ros2_ws/src/AutonomusRcCar_ROS2/my_map.yaml
```
Send a goal via RViz's "2D Nav Goal" (on the dev laptop, see §6) or:
```bash
ros2 topic pub /goal_pose geometry_msgs/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}" \
  --once
```

**`auto_initial_pose` assumes the robot starts at map (0,0).** If you're
placing the robot somewhere else on the saved map, either edit the
`x`/`y` in `nav2_real.launch.py`'s `auto_initial_pose` action, or publish a
corrected pose manually after launch:
```bash
ros2 topic pub --once /initialpose geometry_msgs/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {position: {x: -5.0, y: -3.0, z: 0.0}, orientation: {w: 1.0}}, covariance: [...]}}'
```

### 5d. Combined SLAM + Nav2 (exploration)
```bash
ros2 launch diff_robot_bringup real_robot.launch.py use_rviz:=false
ros2 launch diff_robot_bringup slam_real.launch.py
ros2 launch diff_robot_bringup nav2_real.launch.py slam:=true
```

---

## 6. Visualizing from the dev laptop (RViz over WiFi)

The Pi is normally headless (`use_rviz:=false` everywhere above). Run RViz
on your dev laptop instead:
1. Same WiFi network, matching `ROS_DOMAIN_ID` exported on both machines.
2. `ros2 topic list` on the laptop should show the Pi's topics (`/scan`,
   `/odom`, etc.) — if not, check for router client/AP isolation blocking
   DDS multicast discovery.
3. `rviz2` → Add `/scan` (LaserScan), `/map` (Map) if running SLAM/Nav2 →
   Fixed Frame `map` (Nav2) or `odom` (mapping-only)/`laser` (raw scan check).

---

## 7. The ESP32 hardware interface

`firmware/esp32_low_level_controller` **is** the real-hardware interface —
there is no `ros2_control` plugin to write. It:
- Subscribes `/cmd_vel` (`geometry_msgs/Twist`), runs a PID loop per wheel
  (JGA25-370 + quadrature encoders), drives motor PWM.
- Polls 4 ultrasonic sensors; overrides `/cmd_vel` locally on the MCU if an
  obstacle is too close (independent of the Pi/serial link), and publishes
  `/safety_stop_active` (`std_msgs/Bool`) so the Pi can observe it.
- Reads the onboard MPU6050, publishes `sensor_msgs/Imu` on `/imu/data`.
- Integrates wheel odometry, publishes `nav_msgs/Odometry` on `/odom`.
- Has a `/cmd_vel` watchdog (`CMD_VEL_TIMEOUT_MS`, `config.h`) — stops if no
  command is received in time.
- Connects over its native USB-CDC port (see §4b), fixed 115200 baud.

See `firmware/esp32_low_level_controller/README.md` for Arduino IDE setup,
flashing, and troubleshooting the micro-ROS connection itself.

> There is also `firmware/esp32_diff_drive_controller` in this repo — a
> different sketch that publishes measured `/vehicle_velocity`
> (`geometry_msgs/Twist`) instead of `/odom`, has no safety stop, and has a
> documented unresolved cmd_vel-dependent publish-rate bug. It is **not**
> what `ekf_real.yaml`/`real_robot.launch.py` are built around — only flash
> one sketch to the board, and if you switch to this one, `odom0` in
> `ekf_real.yaml` will need to change since there's no `nav_msgs/Odometry`
> topic to fuse.

**Before trusting `/odom` for navigation:** physically measure the
center-to-center distance between the two driven wheels and compare it
against `WHEEL_SEPARATION_M` in `firmware/esp32_low_level_controller/config.h`
(currently `0.182`) and the `wheel_separation` xacro property in
`diff_robot_description/urdf/robot_control.xacro` (currently `0.2116`,
derived from the URDF's SolidWorks joint origins) — these two currently
disagree. Update both to the measured value.

---

## 8. Troubleshooting on the Pi

### `ros2 topic list` only shows `/parameter_events` and `/rosout`
No micro-ROS session was established between the ESP32 and the agent.
1. **Wrong serial port is the most common cause** — see §4b.
2. Make sure nothing else has the port open (Arduino Serial Monitor, `screen`,
   a second agent instance).
3. The firmware retries the connection every 500ms indefinitely — you
   shouldn't need to reset the board after starting the agent, just wait a
   couple seconds.
4. Bump agent verbosity (`-v6`) and watch for byte-level activity when you
   power-cycle the ESP32 — zero activity means the board isn't reaching the
   agent's port at all (wrong port/cable/driver).

### `[slam_toolbox] Stack overflow / segfault`
`echo "ulimit -s unlimited" >> ~/.bashrc`, then open a new terminal.

### `[amcl] Cannot publish a pose. Please set the initial pose...`
The `auto_initial_pose` action in `nav2_real.launch.py` may fire before AMCL
subscribes to `/initialpose`. Check `ros2 topic info /initialpose` for
subscribers after a few seconds; if none, increase the `TimerAction` period.

### Robot doesn't move when commanding a goal
- `ros2 topic echo /cmd_vel` — is Nav2 publishing?
- `ros2 topic info /cmd_vel` — does it show the ESP32 node as a subscriber
  (proves the micro-ROS link is live)?
- `ros2 lifecycle list /controller_server` — must be "active".
- Check `/safety_stop_active` — the ultrasonic override may be engaged.

### High CPU / Nav2 sluggish on the Pi4
- Increase `local_costmap`/`global_costmap` `update_frequency` intervals and
  costmap `resolution` (coarser) in `nav2_params.yaml`/`nav2_slam_params.yaml`.
- Reduce `slam_toolbox_params.yaml`'s `map_update_interval`, increase
  `throttle_scans`.
- Keep `use_rviz:=false` on the Pi; visualize from the laptop instead (§6).

### `[planner_server] Map is invalid! No map received`
AMCL/slam_toolbox needs a moment to publish `map→odom` after startup. If
Nav2's lifecycle activates too soon, increase `nav2_real.launch.py`'s
`delayed_nav` period (default 5.0s) to 7.0 or 10.0.
