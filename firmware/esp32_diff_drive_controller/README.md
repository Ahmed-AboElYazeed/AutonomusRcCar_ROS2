# ESP32 Differential Drive Controller

Modularized version of the working single-file `cmd_vel` -> PI velocity
control -> motor sketch. Values and control algorithm are unchanged from the
original; the functional additions are publishing the measured vehicle
velocity and MPU6050 IMU data.

## File layout

```
esp32_diff_drive_controller/
├── esp32_diff_drive_controller.ino  # setup(), FreeRTOS tasks, micro-ROS entity wiring
├── config.h / config.cpp            # pins, geometry, gains, timing constants
├── ros_error.h                      # RCCHECK/RCSOFTCHECK macros, errorLoop()
├── encoder.h / encoder.cpp          # quadrature ISRs, tick counters
├── motor.h / motor.cpp              # signed PWM output, stop, error stop
├── control.h / control.cpp          # cmd_vel callback, PI control loop,
│                                       controlGetSnapshot() (mutex-protected)
├── imu.h / imu.cpp                  # MPU6050 read (I2C), mutex-protected
└── telemetry.h / telemetry.cpp      # all publishers, round-robin telemetry,
                                       vehicle velocity, imu
```

## Task architecture (FreeRTOS)

This sketch runs two FreeRTOS tasks instead of a single bare `loop()`:

| Task | Core | Cadence | Responsibility |
|---|---|---|---|
| `controlTask` | 1 | fixed 50 Hz (`vTaskDelayUntil`) | `runControlStep()` (encoders -> PI -> motors) + `imuUpdate()`. Never touches rcl/rclc. |
| `microROSTask` | 0 | spins continuously, publishes every `TELEMETRY_SLOT_MS` | Owns the executor/spin and every `rcl_publish()` call - round-robin telemetry, `/vehicle_velocity`, `/imu/data`. |

**Why**: the original bare-`loop()` version called `rclc_executor_spin_some()` then, sequentially, the control step + IMU read + telemetry publish, all in one thread. When no `/cmd_vel` was flowing, `spin_some()` had nothing to receive and its underlying serial-transport read could take meaningfully longer per call before giving up - and because everything downstream ran in the *same* loop iteration, that latency directly throttled the control loop and every publish rate along with it (confirmed: publish rates only misbehaved when `/cmd_vel` wasn't being published). Splitting the two concerns onto separate tasks removes that coupling entirely - `controlTask`'s cadence no longer depends on whether `spin_some()` found anything to do.

**Only `microROSTask` calls into rcl/rclc.** `controlTask` writes its results into plain shared state (`target_*_rad_s`, `measured_*_rad_s`, `*_pwm_command`, `last_cmd_ms` in `control.cpp`; the IMU sample in `imu.cpp`), each protected by a short `portENTER_CRITICAL`/`portEXIT_CRITICAL` section (`control_mux`, `imu_mux` - same pattern as the pre-existing `encoder_mux`). `microROSTask` never reads that state directly - always through `controlGetSnapshot()` (control.h) or `imuGetLatestSample()` (imu.h), both of which take the lock internally. This mirrors `firmware/esp32_low_level_controller`'s established pattern of keeping all rcl/rclc calls on one task and passing data across tasks as protected snapshots, not raw shared globals.

**MPU6050 dependency**: install `Adafruit MPU6050` via Arduino Library
Manager (pulls in `Adafruit Unified Sensor` and `Adafruit BusIO` as
dependencies — accept installing all of them). Wired on the default
ESP32-S3 I2C pins (`IMU_SDA_PIN`/`IMU_SCL_PIN` = 8/9 in `config.h`, free in
this sketch). If the sensor isn't wired up or isn't found at boot,
`/imu/data` simply doesn't publish — nothing else in the sketch depends on
it, so this fails safe.

Same Arduino-sketch constraint as the other firmware in this repo: all
`.ino`/`.cpp`/`.h` files must sit directly in the sketch folder (no
subfolders), so this is as deep as the split goes.

## Topics

Round-robin telemetry (one per 20ms slot, ~6.25 Hz each):
- `/control/left_target_rad_s`, `/control/left_measured_rad_s`, `/control/left_pwm`
- `/control/right_target_rad_s`, `/control/right_measured_rad_s`, `/control/right_pwm`
- `/encoder/left_ticks`, `/encoder/right_ticks`

Published every `TELEMETRY_SLOT_MS` from `microROSTask` (~50 Hz), independent of the round-robin above:
- **`/vehicle_velocity`** (`geometry_msgs/Twist`) — measured robot linear/angular
  velocity, computed from the filtered wheel speeds via standard
  differential-drive forward kinematics:
  `linear.x = (measured_left_rad_s + measured_right_rad_s)/2 * WHEEL_RADIUS`,
  `angular.z = (measured_right_rad_s - measured_left_rad_s) * WHEEL_RADIUS / WHEEL_SEPARATION`.
- **`/imu/data`** (`sensor_msgs/Imu`) — raw accelerometer (m/s²) and gyro
  (rad/s) from the MPU6050. No onboard sensor fusion, so `orientation` is
  left unset (`orientation_covariance[0] = -1` per REP-145) — fuse on the
  Pi with `robot_localization` instead.

**Known issue - publish rate depends on `/cmd_vel` traffic (unresolved,
under investigation)**: telemetry/vehicle_velocity/imu publish rates have
been observed to only behave correctly while `/cmd_vel` is actively being
published; they degrade when it stops, even after switching to best-effort
QoS and splitting into FreeRTOS tasks (see task table above - neither fixed
it). This matches reports from other people running micro-ROS over serial
on various boards (STM32, ESP32) hitting a similar rate cap independent of
QoS or executor structure - a not-fully-understood characteristic of the
micro-ROS/XRCE-DDS session over serial, not something isolated to this
sketch. Current experiment: `microROSTask` now calls `rmw_uros_ping_agent()`
every 200ms as a keepalive, on the theory that genuine two-way traffic
(which `/cmd_vel` incidentally provides) keeps the session's internal
sync/flush cycle healthy, and that a ping should substitute for it. Not yet
confirmed whether this fully resolves the issue.

**QoS note**: all publishers use `rclc_publisher_init_best_effort`, not
`_init_default`. `_init_default` is RELIABLE QoS, which over the serial
transport caps effective throughput at ~1 Hz regardless of publish rate
(the reliable ACK/retransmit handshake becomes the bottleneck) — a known
micro-ROS-over-serial limitation, not a bug in this code. BEST_EFFORT is
also the conventionally-correct QoS for streaming sensor/telemetry data
(matches `sensor_msgs/Imu`'s usual `SensorDataQoS` in ROS 2). If you add a
publisher for something large (nav_msgs/Odometry-sized or bigger), watch
for it exceeding the ~500-byte default serial MTU under best-effort.

Subscribed:
- `/cmd_vel` (`geometry_msgs/Twist`)

## Notes on the control algorithm (unchanged)

- PI (not PID) per wheel, plus an explicit feedforward term scaled by
  `MOTOR_NOMINAL_RAD_S` so the integral isn't doing all the work from a
  standing start.
- Anti-windup: integral only accumulates when the output isn't saturated, or
  when it's saturated but the error is pushing back the other way.
- Integral resets on a direction change or when the target drops below
  `0.05 rad/s` (treated as a stop command).
- `KP_LEFT`/`KI_LEFT`/`KP_RIGHT`/`KI_RIGHT` are separate per side and are
  plain (non-const) globals in `config.cpp`, in case a future tuning
  interface wants to adjust them at runtime.
