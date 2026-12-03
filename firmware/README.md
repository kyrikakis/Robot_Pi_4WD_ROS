# ESP32 firmware

Our own firmware for the robot's Yahboom MicroROS board (ESP32-S3, 4 MB flash):
the motors and their PID, the encoders and odometry, the head servos, the lidar,
the board's IMU, the buzzer and the battery reading, talking micro-ROS to the Pi
over the CP2102 USB serial link. It replaces Yahboom's closed binary and keeps
its ROS contract; what differs is listed in [DELTAS.md](DELTAS.md).

## Build

On the Mac or the Pi host (Docker, arm64 or x86):

```
firmware/build.sh              # -> firmware/build/
firmware/build.sh menuconfig   # any idf.py command; settings: "Rainbow firmware"
```

The first build clones and compiles micro-ROS (~10 min); later builds take
seconds. Our message package `src/rainbow_esp_msgs` is compiled into micro-ROS
too; changing it (or `app-colcon.meta`) rebuilds micro-ROS. Pins: the ESP-IDF image by digest and the pip packages in
`docker/Dockerfile`, the micro-ROS component commit in `build.sh`, the micro-ROS
sources in `micro_ros.lock`, `bdc_motor` in `dependencies.lock`.

Settings (wheel size, PID gains, kinematics, timeout, servo offsets, baud,
domain) are build options in `main/Kconfig.projbuild`; change the defaults there
(or `sdkconfig.defaults`) so they stay in git. `sdkconfig` itself is generated;
`build.sh` drops its `CONFIG_RAINBOW_` lines before each build, so ours always
come from the defaults (menuconfig changes to them do not last).

## Flash, back up, restore

On the Pi host, where the board is plugged in (`/dev/ttyUSB_ROS`):

```
firmware/esp.sh flash [build_dir]   # default firmware/build
firmware/esp.sh backup [file]       # whole 4 MB flash
firmware/esp.sh restore <file>      # whole-flash image, e.g. the stock backup
firmware/esp.sh info
```

`esp.sh` stops the micro-ROS agent (`rainbow_microros`) for the port and starts
it again; esptool resets the board after writing. It installs a pinned esptool
in `~/esptool-venv` on first use. Flashing does not touch the NVS partition.

A build made on the Mac is copied to the Pi with its `flash_args`
(`bootloader/bootloader.bin`, `partition_table/partition-table.bin`,
`rainbow_esp.bin`), e.g. into `~/esp-builds/<version>/`, then
`esp.sh flash ~/esp-builds/<version>`.

The stock firmware's whole-flash backup (Yahboom V1.1.3, read from this board
2026-11-26, sha256 `39a031317a0c1fbd798c4c4c7cedde33091452ed160fad960ce7714fc0ddb347`)
is kept outside git (it holds Yahboom's WiFi/BLE defaults): in `~/esp-backup/`
on the Pi host and on the owner's Mac. Restoring it was tested.

Check what is running: `ros2 topic echo --once /esp_firmware` (domain 20).

## ROS interface (node `YB_Car_Node`, domain 20, all reliable)

| Topic | Type | Rate | Notes |
|---|---|---|---|
| `cmd_vel` (sub) | geometry_msgs/Twist | | mecanum (`RAINBOW_MECANUM`, default): `linear.x`, `linear.y` (left), `angular.z`; skid-steer: `linear.y` ignored. Silent for 0.5 s -> stop |
| `servo_s1`, `servo_s2` (sub) | std_msgs/Int32 | | degrees; S1 pan [-90, 90], S2 tilt [-90, 20]; jumps there, cancelling a move |
| `servo_goal` (sub) | rainbow_esp_msgs/HeadServoGoal | | a head move: each servo's angle (fractions of a degree), speed and acceleration; stepped every 20 ms servo frame, blending from the current motion (`servo_motion.c`) |
| `beep` (sub) | std_msgs/UInt16 | | 0 off, 1 on, >= 10 on for that many ms |
| `odom_raw` | nav_msgs/Odometry | 20 Hz | `odom_frame` -> `base_footprint`, wheel odometry; `twist.linear.y` sideways on mecanum (0 on skid-steer) |
| `imu` | sensor_msgs/Imu | 25 Hz | off by default (`RAINBOW_PUBLISH_IMU`): `imu_frame`, the board's ICM-42670-P (mounted wrongly, unused) |
| `scan` | sensor_msgs/LaserScan | per revolution | `laser_frame`, 360 x 1 deg from -pi, 0.12-8 m, `scan_time` = measured revolution; only while the lidar sends |
| `battery` | std_msgs/UInt16 | 1 Hz | volts x 10 |
| `esp_firmware` | std_msgs/String | latched | version, build date, IDF version |
| `wheels` | std_msgs/Int32MultiArray | 20 Hz, best effort | while any wheel has a target and 1 s after: per wheel M1..M4 (M1, M2 left) the encoder count since boot, the PID output (PWM ticks before the dead zone, +-200 = full power) and the target x100 (counts per 10 ms) |
| `lidar/enable` (service) | std_srvs/SetBool | | MS200 standby (no ranging, no data) / run; answers once the data has stopped or started (<= 5 s) |
| `pid_kp`, `pid_ki`, `pid_kd`, `pid_kf` (parameters) | double | | motor PID gains and feedforward, 0-50, applied at once, lost on reset (boot values: build options) |
| `motor_load` | std_msgs/Int32MultiArray | every 5 s, best effort | per wheel M1..M4, all since boot: ms driven (powered or cut), ms at >= 90 % output (the stall guard's threshold, "full power"), ms cut by the stall guard, number of cuts. `motor_load` (rainbow_drivers) adds them up across resets in `/data/rainbow/motor_load.yaml` |
| `pwm_test` (parameter) | int | | test: all four wheels at a fixed duty, -100..100 %, straight from the ESP (no cmd_vel, no PID), off after 15 s or at 0. Only with the wheels in the air. `ros2 param` cannot find the node (the agent's graph is off): `ros2 service call /YB_Car_Node/set_parameters rcl_interfaces/srv/SetParameters "{parameters: [{name: pwm_test, value: {type: 2, integer_value: 50}}]}"` |
| `lidar_speed_hz` (parameter) | int | | MS200 rotation, 5-15 Hz; 0 = not set by us. Applied in the background (standby, speed, run, check +-10 %); see `scan_time` |

Lidar, e.g.: `ros2 service call /lidar/enable std_srvs/srv/SetBool "{data: false}"`,
`ros2 param set /YB_Car_Node lidar_speed_hz 8`. The commands are Oradar's
(MIT-licensed MS200 SDK; the same frames are in the MS200k manual); see the top
of `main/lidar.c`. At boot the firmware puts the lidar in standby; on the Pi,
`lidar_power` (rainbow_drivers, started with the agent) turns it on only when
the robot needs it: while mapping, while moving and 30 s after, while the brain
asks (`/lidar/wanted`), never while lifted (`/lifted`).

## Code

`main/`: `uros.c` (node, topics, agent connection), `motors.c` (PWM, encoders,
PID), `lidar.c` (MS200), `imu.c`, `servos.c` (with `servo_motion.c`, the head
moves; `test/test_servo_motion.py` compares it with the head node's model:
`python3 -m pytest firmware/test`, needs a C compiler), `beep.c`, `battery.c`,
`transport.c` (UART0). The board's pin map is at the top of `rainbow.h`. All
written against ESP-IDF's drivers; the pin map and constants were taken from
Yahboom's sample code, none of their code is used.
