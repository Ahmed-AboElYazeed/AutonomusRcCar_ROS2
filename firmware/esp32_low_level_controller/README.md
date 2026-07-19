# ESP32-S3 Low-Level Controller

FreeRTOS + micro-ROS firmware for the autonomous RC car's motor/safety controller.
Runs on the ESP32-S3 as an **Arduino IDE sketch**, talks to the Raspberry Pi
over USB serial via micro-ROS.

## Responsibilities
- Subscribes to `/cmd_vel` (`geometry_msgs/Twist`), converts to per-wheel
  angular velocity targets, runs a PID loop per wheel (JGA25-370 + encoder
  feedback), drives motor PWM.
- Polls 4 ultrasonic sensors (front/rear/left/right) at 20 Hz; if an obstacle
  is inside `US_SAFETY_STOP_M`, overrides `/cmd_vel` **locally on the MCU** —
  this safety behavior does not depend on the Pi or the serial link.
- Reads IMU, publishes `sensor_msgs/Imu` on `/imu/data`.
- Integrates wheel odometry, publishes `nav_msgs/Odometry` on `/odom`.
- Publishes `std_msgs/Bool` on `/safety_stop_active` so the Pi can log/display
  when the on-device safety override is engaged.
- Watchdog: if no `/cmd_vel` is received for `CMD_VEL_TIMEOUT_MS`, stops.
- micro-ROS connection is a retrying state machine (`microROSTask`), not a
  one-shot init: it pings for the agent every 500ms until found, connects,
  then keeps pinging every 200ms while connected and rebuilds the session if
  the agent disappears. This means **you don't need to reset the board after
  starting the agent** — it'll pick up the connection on its own within
  ~0.5s. (Older versions of this sketch did a single blocking connect at
  boot, which silently failed forever if the agent wasn't already running.)

## Task layout (see `config.h` for rates/pins)
| Task | Core | Rate | Purpose |
|---|---|---|---|
| `motorControlTask` | 1 | 100 Hz | PID + safety-aware cmd_vel application + odom integration |
| `ultrasonicTask` | 1 | 20 Hz | Safety polling of 4x HC-SR04-style sensors |
| `imuTask` | 0 | 50 Hz | IMU sampling |
| `microROSTask` | 0 | 100 Hz | Connection state machine + executor spin + periodic imu/odom/safety publish |

## Sketch layout
Arduino sketches can't use `src/`/`include/` subfolders — every `.ino`/`.cpp`/`.h`
file must sit directly in the sketch folder, which is what's here:

```
esp32_low_level_controller/
├── esp32_low_level_controller.ino   # setup()/loop(), FreeRTOS tasks, micro-ROS wiring
├── config.h                          # pins, physical constants, task rates, PID gains
├── pid.h                             # PID controller class
├── encoder.{h,cpp}                   # quadrature encoder ISR reader
├── motor_control.{h,cpp}             # motor PWM driver + diff-drive kinematics
├── ultrasonic.{h,cpp}                # HC-SR04-style trig/echo read
└── imu.{h,cpp}                       # IMU interface (stub — fill in your driver)
```
The Arduino IDE automatically compiles all `.cpp`/`.h` files in this folder
together with the `.ino` — just open `esp32_low_level_controller.ino`.

## Arduino IDE setup

This firmware targets **ESP32 core 3.x** (tested with 3.3.x) + the
**`jazzy` release of `micro_ros_arduino`**. Older tutorials online reference
`set_microros_serial_transports(Serial)` and 921600 baud — that's the
pre-jazzy API and does not exist in the current library. This sketch already
uses the current API (`set_microros_transports()`, fixed 115200 baud) and
core-3.x-compatible LEDC calls, so no code changes should be needed on your
end; just match the library/board setup below.

1. **Install the ESP32 board package** (any recent 3.x is fine): File →
   Preferences → "Additional boards manager URLs" →
   `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`,
   then Tools → Board → Boards Manager → search "esp32" (Espressif Systems) →
   install. (Older 2.0.x releases may not list "ESP32S3 Dev Module" at all,
   which is why 3.x is the simpler path here.)
2. **Install `micro_ros_arduino`**: download the `jazzy` release from
   [micro-ROS/micro_ros_arduino releases](https://github.com/micro-ROS/micro_ros_arduino/releases)
   and add it via Sketch → Include Library → Add .ZIP Library (or drop the
   unzipped folder straight into `~/Arduino/libraries/micro_ros_arduino`).
   It's not in the Library Manager index.
3. **Board settings** (Tools menu), ESP32-S3 dev board:
   - Board: "ESP32S3 Dev Module"
   - USB CDC On Boot: **Enabled** (needed for native USB serial on S3)
   - Partition Scheme: **Huge APP (3MB No OTA/1MB SPIFFS)** — micro-ROS is large
   - Upload Speed: 921600 (this is the *flashing* speed, unrelated to the
     115200 runtime serial link micro-ROS uses once running)
4. Open `esp32_low_level_controller.ino` and click Upload.

## Before flashing
1. **Pin map**: edit `config.h` to match your actual wiring (motor driver,
   encoders, ultrasonic trig/echo, IMU I2C pins/address).
2. **IMU library**: uses an MPU6050 via the `Adafruit_MPU6050` library.
   Install via Library Manager: `Adafruit MPU6050` (this pulls in
   `Adafruit Unified Sensor` and `Adafruit BusIO` as dependencies — accept
   installing all of them). If you're using a different IMU, `imu.h`/`imu.cpp`
   are the only files that need to change — the rest of the firmware only
   depends on the `ImuSample` struct.
3. **Encoder counts/rev**: `ENCODER_COUNTS_PER_REV` in `config.h` is set to
   990, measured directly via `firmware/Tests/test1_encoder_ppr` — re-measure
   and update this if you swap encoders/motors.
4. **PID gains**: `PID_KP/KI/KD` in `config.h` are a starting point; tune on
   the bench (wheel off the ground) before tuning on the full robot.
5. **Baud rate**: fixed at 115200 by `micro_ros_arduino`'s default transport
   (`set_microros_transports()`, no way to configure this without patching
   the library) — the agent side must use 115200 too (see below).

## Running the micro-ROS agent (on the Pi)
The Pi side is started as part of `diff_robot_bringup/launch/real_robot.launch.py`
(see `README_RPI_DEPLOYMENT.md`), which wraps:
```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
```
Note: native-USB-CDC boards (this one, per "USB CDC On Boot: Enabled" above)
usually enumerate as `/dev/ttyACM0`, not `/dev/ttyUSB0` — confirm with
`ls /dev/tty*` before/after plugging in (see `README_RPI_DEPLOYMENT.md` §4b).
Once connected, the ESP32 node appears publishing `/imu/data`, `/odom`,
`/safety_stop_active` and subscribing to `/cmd_vel`.

## Custom message note
`rc_car_msgs/UltrasonicArray` exists on the ROS 2 side for future use (e.g. if
you want raw 4-sensor data on the Pi for diagnostics/visualization), but this
firmware currently only publishes the aggregate `/safety_stop_active` bool to
keep the micro-ROS build simple (no custom-interface rebuild required). Adding
`UltrasonicArray` support to `micro_ros_arduino` requires rebuilding its
prebuilt static lib with the extra package included (see the micro_ros_arduino
docs' "Adding custom messages" section) — more involved than the PlatformIO
`extra_packages` route, so it's left as a later step.

## Troubleshooting

**`error: 'ledcSetup' was not declared in this scope`** / `'ledcAttachPin' was
not declared` — ESP32 core 3.x removed the old channel-based LEDC API.
Already handled: `motor_control.cpp`/`.h` branch on `ESP_ARDUINO_VERSION` at
compile time and use `ledcAttach(pin, freq, res)` / `ledcWrite(pin, duty)` on
3.x, or the old `ledcSetup`/`ledcAttachPin`/`ledcWrite(channel, duty)` on
2.x. Nothing to change — this works on either core version as shipped.

**`error: call of overloaded 'begin(int, int, int)' is ambiguous`** (on
`Wire.begin(...)`) — a known overload-resolution issue in some arduino-esp32
`TwoWire::begin()` signatures when called with plain `int` args. Already
handled in `imu.cpp` by casting the frequency arg to `uint32_t` explicitly
(`Wire.begin((int)sda, (int)scl, (uint32_t)freq)`); use the same explicit
casts if you add other `Wire.begin(...)` calls.

**`error: 'set_microros_serial_transports' was not declared in this scope`**
(`did you mean 'set_microros_wifi_transports'`) — this is **not** a
core-version or chip-target problem. The `jazzy` release of
`micro_ros_arduino` simply renamed the transport init API: the old
`set_microros_serial_transports(Serial)` (from humble/iron-era tutorials,
and what you'll see in most guides you find online) doesn't exist anymore.
The current API is the no-arg `set_microros_transports()`, which opens
`Serial` internally at a **fixed 115200 baud** (see
`micro_ros_arduino/src/default_transport.cpp`). This sketch already calls
the correct function — if you still hit this error, double check the
`micro_ros_arduino` folder in `~/Arduino/libraries/` is actually the `jazzy`
release (check `library.properties` inside it: should say
`version=2.0.x-jazzy`) and that there isn't a second, older
`micro_ros_arduino` copy shadowing it elsewhere on your library path.

**Agent runs fine (`running... fd: 3`) but `ros2 topic list` only shows
`/parameter_events` and `/rosout`** — no session was ever established
between the ESP32 and the agent. Checklist, in order:
1. **Wrong serial port is the most common cause.** `/dev/ttyACM0` vs
   `/dev/ttyUSB0` depends on whether "USB CDC On Boot" is Enabled (native USB
   → usually `ttyACM0`) or Disabled (UART bridge → usually `ttyUSB0`).
   Confirm with `ls /dev/tty*` before/after plugging in the board, or
   `dmesg | tail` right after plugging in.
2. **Make sure nothing else has the port open** (Arduino Serial Monitor,
   `screen`, `minicom`, a second agent instance) — only one process can hold
   it, and the agent will still print `running...` even if the ESP32-side
   handshake never completes for unrelated reasons.
3. **Reflash with the current sketch and let it run a few seconds.** This
   sketch now retries the connection every 500ms indefinitely (see "Task
   layout" above), so once the agent is running and the port is correct, it
   should connect within a second or two without needing a manual reset. If
   you're still on an older build of this sketch that does a single
   one-shot connect at boot, press the EN/RESET button on the ESP32 *after*
   the agent is already running.
4. If it still doesn't connect, bump agent verbosity (`-v6`, which you
   already have) and watch for any byte-level activity at all when you
   power-cycle the ESP32 — zero activity means the board isn't reaching the
   agent's port (wrong port/cable/driver), not a protocol-level failure.
