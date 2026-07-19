# diff_robot_description

ROS 2 (Humble) robot description package for an **autonomous differential-drive
RC car**. Contains the URDF/xacro model, meshes, sensor definitions and Gazebo
plugins used by both simulation and the real-hardware stack.

---

## Robot Overview

| Item | Value |
|------|-------|
| Drive type | Differential drive (2 driven rear wheels) |
| Front wheels | 2 passive caster wheels (fixed, low-friction) |
| Wheel radius | `0.0325 m` (JGA25-370 gearbox motor) |
| Wheel separation | `0.2116 m` |
| Chassis footprint | `0.28 × 0.17 × 0.142 m` |
| Sensors | RPLidar A2M8 (2D lidar, 400 samples, 0.15-12m), IMU |
| Lidar scan height | `0.189 m` above ground |
| Low-level controller | ESP32-S3 (PID on motors, ultrasonic safety) |
| High-level controller | Raspberry Pi (Ubuntu 24.04, nav2, robot_localization, slam_toolbox) |

---

## Package Layout

```
diff_robot_description/
├── meshes/                      # SolidWorks-exported STLs (visual only)
│   ├── base_link.STL            # 11.35 MB / 227k tris (visual only!)
│   ├── left_wheel_link.STL
│   ├── right_wheel_link.STL
│   ├── left_caster_link.STL
│   ├── right_caster_link.STL
│   └── lidar_link.STL
├── urdf/
│   ├── robot.xacro              # Root file — declares sim_mode, includes others
│   ├── solidworks_gen.xacro     # Mechanical tree: base_footprint, chassis, wheels, casters
│   ├── sensors.xacro            # IMU + RPLidar (links + Gazebo plugins)
│   └── robot_control.xacro      # ros2_control (real) OR gazebo_ros_diff_drive (sim)
├── package.xml
└── CMakeLists.txt
```

---

## Xacro File Breakdown

### `robot.xacro` (root)
Declares the `sim_mode` argument and includes the three sub-files.
```xml
<xacro:arg name="sim_mode" default="true"/>   <!-- true=Gazebo, false=real/mock -->
<xacro:include filename="solidworks_gen.xacro"/>
<xacro:include filename="sensors.xacro"/>
<xacro:include filename="robot_control.xacro"/>
```

### `solidworks_gen.xacro` (mechanical)
The kinematic tree generated from SolidWorks, then hand-fixed:

```
base_footprint                    ← root, on the ground plane (z=0)
└── base_link                     ← dummy nav frame (no geometry)
    └── chassis_link              ← SolidWorks geometry + inertials
        ├── imu_link              ← IMU (fixed)
        ├── lidar_link            ← RPLidar A2M8 (fixed)
        ├── left_wheel_link       ← continuous joint (driven)
        ├── right_wheel_link      ← continuous joint (driven)
        ├── left_caster_link      ← fixed (passive)
        └── right_caster_link     ← fixed (passive)
```

Key decisions:
- **`base_footprint`** added as the root link (required by nav2 &
  robot_localization). It is the projection of the robot onto the ground.
- **Collision = analytic primitives**, NOT meshes. The `base_link.STL` is
  11.35 MB / 227,092 triangles — loading it as collision would cripple physics
  and the nav costmap. Instead:
  - chassis → `box 0.28 × 0.17 × 0.142`
  - wheels → `cylinder r=0.0325 l=0.0298`
  - casters → `sphere r=0.020`
  - Visual still uses the STLs (looks right in RViz/Gazebo).
- **Inertials kept from SolidWorks** (accurate mass/CoG/inertia tensors).
- **Wheel joint axis = `0 0 1`** so positive commanded velocity = forward.
- **Caster friction = `0.001`** (mu1/mu2) — they are rigidly attached with no
  swivel joint, so they must slide freely or they fight differential steering.
  Driven wheels have `mu1=mu2=1.0` for traction.

### `sensors.xacro` (sensors)
| Sensor | Link | Gazebo plugin | Topic | Rate |
|--------|------|---------------|-------|------|
| IMU | `imu_link` | `libgazebo_ros_imu_sensor.so` | `/sensors/imu/data_raw` | 100 Hz |
| Lidar | `lidar_link` | `libgazebo_ros_ray_sensor.so` | `/scan` | 10 Hz |

Lidar config mimics the RPLidar A2M8: 400 samples, ±3.14159 rad, 0.15–12 m range.
The lidar joint Z was raised from `0.0964` to `0.13` (final scan height ~0.19 m).
The lidar mesh was modeled with a horizontal spin axis, so the visual is rotated
`+90°` about X to make the spin axis vertical (Z). The collision is an analytic
vertical cylinder (no rotation needed).

### `robot_control.xacro` (control — mode-dependent)
Switches between two backends based on `sim_mode`:

| `sim_mode` | Hardware plugin | Drive topic | Odom topic |
|------------|-----------------|-------------|------------|
| `true` (Gazebo) | `libgazebo_ros_diff_drive.so` | `/cmd_vel` | `/odom` |
| `false` (real/mock) | `mock_components/GenericSystem` | via ros2_control | via ros2_control |

**Why not `gazebo_ros2_control`?** It has a known Humble bug: it cannot parse the
multi-line URDF XML when `robot_description` is passed as a `--param` override,
so the controller_manager never starts. `gazebo_ros_diff_drive` is simpler and
provides the same `/cmd_vel`, `/odom`, `/joint_states`, and `odom → base_footprint`
TF without needing a controller_manager. The real-hardware path keeps
`ros2_control` so your ESP32 driver can later replace the `GenericSystem` mock.

**Speed-tracking fix**: The default Gazebo diff drive plugin params (`max_wheel_torque: 1.0`,
P gain: 1.0, I gain: 0.0) were too weak to overcome joint friction (2.0 N·m), causing the
robot to move at 0.21 m/s when commanded 0.5 m/s. The fix:
- `max_wheel_torque`: 1.0 → 5.0 N·m
- P gain: 1.0 → 50.0
- I gain: 0.0 → 0.1
- Wheel joint friction: 2.0 → 0.1

---

## Physical Constants (defined in `robot_control.xacro`)

```xml
<xacro:property name="wheel_separation" value="0.2116"/>   <!-- verified from joints -->
<xacro:property name="wheel_radius"      value="0.0325"/>   <!-- JGA25-370 -->
<xacro:property name="max_wheel_velocity" value="10.0"/>    <!-- rad/s -->
```

These are consumed by the diff_drive plugin and must match the joint origins in
`solidworks_gen.xacro`:
```
left_wheel_joint  origin xyz="-0.07135  0.10579 -0.0264"
right_wheel_joint origin xyz="-0.07135 -0.10581 -0.0264"
→ separation = 0.10579 - (-0.10581) = 0.2116 m  ✓
```

---

## Testing the URDF

### 1. Parse the xacro (both modes)
```bash
source /opt/ros/humble/setup.bash
source ~/ITI_Files/ROS/ROS_Learning/catKin_ws/install/setup.bash
cd diff_robot_description/urdf

xacro robot.xacro sim_mode:=true  -o /tmp/robot_sim.urdf
xacro robot.xacro sim_mode:=false -o /tmp/robot_real.urdf
```

### 2. Validate the kinematic tree
```bash
check_urdf /tmp/robot_sim.urdf
```
Expected root: `base_footprint` with 7 leaf frames under `chassis_link`.

### 3. Generate a PDF diagram of the TF tree
```bash
urdf_to_graphviz /tmp/robot_sim.urdf my_robot_tree
# produces my_robot_tree.gv + my_robot_tree.pdf
```

### 4. Visualize in RViz (no simulation)
```bash
ros2 launch diff_robot_bringup rsp.launch.py sim_mode:=false
```
This launches `robot_state_publisher` + `joint_state_publisher_gui` + RViz. Drag
the wheel sliders to confirm the joints spin.

---

## Bugs Fixed (vs. the original SolidWorks export)

| # | Bug | Fix |
|---|-----|-----|
| 1 | Right wheel `damping="1.1"`, left `"0.1"` (asymmetric) | Both `0.1` |
| 2 | Lidar visual rpy `pi/2 0 0` but collision rpy `0 0 0` (mismatched) | Collision → analytic vertical cylinder |
| 3 | Caster joints had meaningless `<axis xyz="0 0 0"/>` | Removed |
| 4 | Empty `material name=""` everywhere (Gazebo warnings) | All materials named |
| 5 | No `base_footprint` (nav2/robot_localization need it) | Added as root |
| 6 | Collision used full-detail meshes (11 MB base) | Replaced with primitives |
| 7 | `sim_mode` arg used but never declared | Declared with default `true` |
| 8 | Wheel axis `0 0 -1` → robot drove backward | Flipped to `0 0 1` |

---

## Dependencies

```bash
sudo apt install -y \
  ros-humble-xacro \
  ros-humble-urdf \
  ros-humble-robot-state_publisher \
  ros-humble-joint-state-publisher \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-gazebo-ros2-control
```

---

## Notes for the Real Hardware Path

When you move from sim to the real robot, there is no `ros2_control` involved
at all — `firmware/esp32_low_level_controller` (Arduino + micro-ROS, native
USB-CDC to the Pi) already **is** the hardware interface:
1. Launch with `sim_mode:=false` — this skips the Gazebo plugins in
   `robot_control.xacro`; there's no ros2_control mock to load either.
2. The ESP32 subscribes `/cmd_vel` directly and runs its own PID (JGA25-370 +
   encoders), no PWM bridging code needed on the Pi.
3. The ultrasonic safety override lives on the ESP32 (low-level), not in the
   URDF — it overwrites the wheel velocities before generating PWM,
   independent of the Pi/serial link.
4. The IMU plugin in this URDF is Gazebo-only; on the real robot the ESP32
   publishes `/imu/data` directly (see `diff_robot_bringup/config/ekf_real.yaml`).
5. See `README_RPI_DEPLOYMENT.md` for the full bring-up (`real_robot.launch.py`).
