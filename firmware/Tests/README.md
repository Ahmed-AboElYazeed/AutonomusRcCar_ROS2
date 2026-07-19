# Firmware module tests

Standalone Arduino sketches for bench-testing individual pieces of the
low-level controller in isolation, before trusting the full
`esp32_low_level_controller` firmware. Each test is self-contained (no
dependency on the main firmware's files) so you can open just its `.ino` in
the Arduino IDE. These map onto Phase 1/2 of `docs/implementation_plan.md`.

| Test | What it checks | Needs micro-ROS agent? |
|---|---|---|
| `test1_encoder_ppr` | Real encoder counts-per-revolution, by hand-spinning a wheel | No |
| `test2_cmd_vel_pid` | `/cmd_vel` reception + single-wheel PID against real encoder feedback | Yes |
| `test3_pid_tune_left` | LEFT motor PI tuning, using the exact algorithm from `esp32_diff_drive_controller` | Yes |
| `test4_pid_tune_right` | RIGHT motor PI tuning, using the exact algorithm from `esp32_diff_drive_controller` | Yes |

## test1_encoder_ppr

Reads both encoders' raw pulse counts and prints them over the normal
USB Serial connection (no micro-ROS involved, so no port conflicts). Spin a
wheel by hand exactly N full revolutions (10 recommended) and read the
count to compute real CPR = count / N. Feed that back into
`ENCODER_COUNTS_PER_REV` in `firmware/esp32_low_level_controller/config.h`
if you re-measure (currently set to 990, measured this way).

## test2_cmd_vel_pid

Subscribes to `/cmd_vel` over micro-ROS and drives one motor (left, by
default) with PID against its real encoder, printing the received command
and PID internals continuously. Because micro-ROS owns the USB `Serial`
port for its own binary protocol, debug output goes out `Serial1` on the
ESP32-S3's UART0 pins (43=TX/44=RX) instead — wire a USB-serial adapter
there to watch it, or skip that and just watch the wheel respond.

It also publishes two topics so you can monitor/plot the loop from the Pi
without needing that second UART at all:
- `/wheel_speed_mps` (`std_msgs/Float32`) — measured wheel linear speed, m/s
- `/cmd_vel_error_mps` (`std_msgs/Float32`) — requested `linear.x` minus
  measured wheel speed, m/s (reflects the watchdog: reads as the full
  target once `/cmd_vel` goes stale and the requested value is zeroed out)

```bash
ros2 topic echo /wheel_speed_mps
ros2 topic echo /cmd_vel_error_mps
# or plot both together:
ros2 run rqt_plot rqt_plot /wheel_speed_mps/data /cmd_vel_error_mps/data
```

Run the same micro-ROS agent command used for the main firmware:
```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
```
then from another terminal:
```bash
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.2, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" -r 10
```
Ctrl+C the publisher and confirm the wheel stops within `CMD_VEL_TIMEOUT_MS`
(the watchdog test — `/cmd_vel_error_mps` should jump to ~0.2 once it does).
Use this sketch, `/wheel_speed_mps`, and `rqt_plot` to tune `PID_KP/KI/KD`
with the wheel off the ground before copying the tuned values into the main
firmware's `config.h`.

## test3_pid_tune_left / test4_pid_tune_right

Tune each wheel's PI gains in isolation from the other, using the *exact*
`calculatePICommand` (PI + feedforward + anti-windup) copied verbatim from
`firmware/esp32_diff_drive_controller/control.cpp` — not a simplified
stand-in, so what you tune here transfers directly.

Each one has its own `TICKS_PER_REV_LEFT`/`TICKS_PER_REV_RIGHT` constant near
the top (the "ppr parameter") — left and right encoders can differ slightly
between units, so tune/verify each side independently via
`test1_encoder_ppr` rather than assuming they match.

Both subscribe to the real `/cmd_vel` and apply the same differential-drive
inverse kinematics as the full controller (`left = linear.x - angular.z *
WHEEL_SEPARATION/2`, `right = linear.x + angular.z * WHEEL_SEPARATION/2`), so
a turning command affects the wheel's target the same way it would in the
full two-wheel controller — publish `angular.z: 0` if you want to isolate
pure straight-line tuning.

Each publishes 4 topics every control step (50 Hz) for monitoring/plotting:
- `/tune/left_target_rad_s` / `/tune/right_target_rad_s`
- `/tune/left_measured_rad_s` / `/tune/right_measured_rad_s`
- `/tune/left_error_rad_s` / `/tune/right_error_rad_s`
- `/tune/left_pwm` / `/tune/right_pwm`

```bash
ros2 run rqt_plot rqt_plot /tune/left_target_rad_s/data /tune/left_measured_rad_s/data
```

Same agent command and `/cmd_vel` publish pattern as `test2_cmd_vel_pid`
(see above). Once you're happy with `KP_LEFT/KI_LEFT` or `KP_RIGHT/KI_RIGHT`,
copy them into `firmware/esp32_diff_drive_controller/config.cpp`.

## Pin maps

All tests default to the same pins as `esp32_diff_drive_controller/config.h`
for whichever peripherals they touch — edit the `#define`s at the top of
each `.ino` if your wiring differs. Note `test1_encoder_ppr` and
`test2_cmd_vel_pid` predate `esp32_diff_drive_controller` and use its
predecessor `esp32_low_level_controller`'s pin map/PID class instead; if
you've since standardized on `esp32_diff_drive_controller`, prefer
`test3_pid_tune_left`/`test4_pid_tune_right` for actual gain tuning.
