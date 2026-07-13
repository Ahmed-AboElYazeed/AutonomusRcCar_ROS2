# Step 2 — Nav2 Navigation Stack

## What this step covers

- Configure the Nav2 stack for this robot (planner, controller, costmaps)
- Run full SLAM + Navigation simultaneously
- Run Navigation on a previously saved map
- Tune parameters for RPi5 deployment

---

## Files created

| File | Purpose |
|------|---------|
| `diff_robot_bringup/config/nav2_params.yaml` | Full Nav2 config (saved-map mode with static_layer) |
| `diff_robot_bringup/config/nav2_slam_params.yaml` | Nav2 config for SLAM mode (no static_layer, live obstacle layer) |
| `diff_robot_bringup/launch/nav2.launch.py` | Combined launch: Gazebo + robot + SLAM or localization + Nav stack + RViz |

The `nav2_params.yaml` contains config for these Nav2 nodes:
- `amcl` — Adaptive Monte Carlo Localization (used when `slam:=false`)
- `bt_navigator` — Behavior tree-based navigation
- `controller_server` — DWB local planner (trajectory following)
- `planner_server` — NavFn / A* global planner
- `global_costmap` / `local_costmap` — Obstacle inflation layers
- `map_server` / `map_saver` — Load/save maps
- `velocity_smoother` — Smooths cmd_vel to prevent jerky motion
- `behavior_server` — Recovery behaviors (spin, backup, etc.)
- `waypoint_follower` — Multi-go waypoint navigation
- `smoother_server` — Path smoothing

---

## Robot-specific adaptations

Everything in `nav2_params.yaml` is tuned for this robot:

| Parameter | Value | Why |
|-----------|-------|-----|
| `robot_base_frame` | `base_footprint` | Matches URDF root frame |
| `footprint` | `[[0.14,0.085], [0.14,-0.085], [-0.14,-0.085], [-0.14,0.085]]` | Chassis 0.28×0.17 m |
| `max_vel_x` | 0.5 m/s | Matches diff_drive controller limit |
| `acc_lim_x` | 0.5 m/s² | Matches diff_drive acceleration limit |
| `max_vel_theta` | 1.5 rad/s | Slightly below hardware limit (2.0) for smooth turns |
| `laser_max_range` | 12.0 m | RPLidar A2M8 max range |
| `laser_min_range` | 0.15 m | RPLidar A2M8 min range |
| `robot_model_type` | `DifferentialMotionModel` | Differential drive (not omnidirectional) |

---

## How the launch works

`nav2.launch.py` supports two modes controlled by the `slam` argument:

### Mode 1: SLAM + Navigation (exploration)
```
slam:=true
```
Runs: Gazebo → robot → **slam_toolbox (mapping)** → Nav stack → RViz

Use this to explore an unknown environment while navigating to goals.
The map is built live and Nav2 paths around obstacles as they appear.

### Mode 2: Localization on a saved map
```
slam:=false map:=/path/to/map.yaml
```
Runs: Gazebo → robot → **map_server + AMCL** → Nav stack → RViz

Use this after you've saved a map from Step 1. The robot localizes
within the known map and navigates normally.

---

## Key tuning parameters in nav2_params.yaml

### Controller (DWB local planner)

File: `nav2_params.yaml` → `controller_server.FollowPath`

| Parameter | Default | Effect |
|-----------|---------|--------|
| `max_vel_x` | 0.5 | Maximum forward speed (m/s) |
| `max_vel_theta` | 1.5 | Maximum rotation speed (rad/s) |
| `acc_lim_x` | 0.5 | Forward acceleration (m/s²) |
| `acc_lim_theta` | 1.5 | Rotational acceleration (rad/s²) |
| `sim_time` | 1.7 | How far ahead to simulate trajectories (longer = smoother but slower) |
| `vx_samples` | 20 | Velocity samples to test (higher = better paths but more CPU) |
| `path_distance_bias` | via PathDist.scale: 32.0 | How strongly to follow the global path |
| `goal_distance_bias` | via GoalDist.scale: 24.0 | How aggressively to move toward the goal |
| `obstacle_distance_bias` | via BaseObstacle.scale: 0.02 | How strongly to avoid obstacles |

### Planner (global path)

| Parameter | Default | Effect |
|-----------|---------|--------|
| `use_astar` | false | Use A* instead of NavFn (finds better paths, more CPU) |
| `tolerance` | 0.5 | How close to goal the path needs to reach |

### Costmaps

| Parameter | Default | Effect |
|-----------|---------|--------|
| `local_costmap.update_frequency` | 5.0 Hz | How often to update local costmap (higher = more CPU) |
| `local_costmap.width/height` | 3.0 m | Size of local costmap window |
| `global_costmap.update_frequency` | 1.0 Hz | How often to update global costmap |
| `inflation_radius` | 0.55 m | How far obstacles are "inflated" for clearance |
| `cost_scaling_factor` | 3.0 | How steeply cost drops with distance from obstacle |

### Velocity smoother

| Parameter | Default | Effect |
|-----------|---------|--------|
| `max_velocity` | [0.5, 0.0, 1.5] | Clamps output velocities |
| `max_accel` | [0.5, 0.0, 1.5] | Smooths acceleration ramps |

---

## For RPi5 deployment

### SLAM only (no Nav2)

See the Pi-optimized params in Step 1's README. Main changes:
- `map_update_interval: 5.0`
- `throttle_scans: 2`
- `resolution: 0.1` (if needed)

### Nav2 on Pi

On the RPi5, the Nav2 stack can be CPU-intensive. Optimize:

```yaml
# Overrides in nav2_params.yaml for Pi
local_costmap:
  update_frequency: 2.0      # 5.0 -> 2.0
  resolution: 0.1            # 0.05 -> 0.1 (coarser = less CPU)

global_costmap:
  update_frequency: 0.5      # 1.0 -> 0.5
  resolution: 0.1

controller_server:
  controller_frequency: 10.0 # 20.0 -> 10.0
  FollowPath:
    vx_samples: 10           # 20 -> 10
    vtheta_samples: 10       # 20 -> 10
    sim_time: 1.0            # 1.7 -> 1.0

planner_server:
  expected_planner_frequency: 10.0  # 20.0 -> 10.0

velocity_smoother:
  smoothing_frequency: 10.0  # 20.0 -> 10.0
```

### Required packages on Pi

```bash
sudo apt install ros-humble-nav2-bringup ros-humble-nav2-* ros-humble-dwb-*
```

---

## Commands

### On development PC (simulation)

```bash
# Source workspace
source ~/ITI_Files/ROS/ROS_Learning/catKin_ws/install/setup.bash

# Build
colcon build --packages-select diff_robot_description diff_robot_bringup

# === Option A: SLAM + Navigation (explore unknown environment) ===
ros2 launch diff_robot_bringup nav2.launch.py slam:=true

# === Option B: Navigation on a saved map ===
# First, create a map with slam.launch.py (see Step 1), then:
ros2 launch diff_robot_bringup nav2.launch.py \
  slam:=false \
  map:=/home/zee/my_map.yaml

# === Send a navigation goal (in another terminal) ===
ros2 topic pub /goal_pose geometry_msgs/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}" \
  --once

# Or use RViz "2D Nav Goal" button to click a goal on the map

# === Cancel navigation ===
ros2 action cancel /navigate_to_pose
```

### On Raspberry Pi 5 (later — real robot)

```bash
# Source workspace
source /path/to/workspace/install/setup.bash
ulimit -s unlimited

# Navigation on saved map (no Gazebo, real robot)
ros2 launch nav2_bringup localization_launch.py \
  map:=/home/pi/my_map.yaml \
  params_file:=/path/to/nav2_params.yaml \
  use_sim_time:=false

ros2 launch nav2_bringup navigation_launch.py \
  params_file:=/path/to/nav2_params.yaml \
  use_sim_time:=false

# Or use a combined launch if ported:
ros2 launch diff_robot_bringup nav2.launch.py \
  slam:=false \
  map:=/home/pi/my_map.yaml \
  use_sim_time:=false
```

### Testing and debugging

```bash
# Check that the robot gets a path
ros2 action list -t

# View Nav2 lifecycle nodes
ros2 lifecycle list /controller_server
ros2 lifecycle list /planner_server

# Monitor velocity commands
ros2 topic echo /cmd_vel

# Check costmap
ros2 topic echo /local_costmap/costmap_raw

# Reinitialize AMCL pose if localization is wrong
ros2 service call /reinitialize_global_localization std_srvs/Empty
```

---

## Troubleshooting

### Robot doesn't appear in RViz

**Cause**: RViz fixed frame was `map`, which doesn't exist until slam_toolbox or AMCL publishes the `map->odom` transform. The frame takes a few seconds to appear after startup.

**Fixed**: RViz fixed frame changed to `odom` (always available from the Gazebo diff drive plugin). The Map display still works correctly because RViz can transform from `map` to `odom`.

### Global costmap errors — "No map received"

**Cause**: When running in SLAM mode (`slam:=true`), the global_costmap tried to use a `static_layer` that subscribes to `/map`. Before slam_toolbox publishes the first map, this layer times out.

**Fixed**: Two separate params files are now auto-selected by the launch:
- `slam:=true`  → uses `nav2_slam_params.yaml` (global_costmap uses `obstacle_layer` only, no static_layer)
- `slam:=false` → uses `nav2_params.yaml` (global_costmap uses `static_layer` from the saved map)

### Map not loaded in localization mode

**Cause**: `map:=` argument was empty, so map_server got `yaml_filename: ""`.

**Fix**: Always provide a valid map path when using `slam:=false`:
```bash
ros2 launch diff_robot_bringup nav2.launch.py slam:=false map:=/home/zee/my_map.yaml
```

