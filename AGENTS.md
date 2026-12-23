# AGENTS.md

Guidance for AI coding agents (and people) working on this repo. Read the
README first for hardware setup and day-to-day commands; this file covers what
the code does not tell you.

## What this is

Rainbow is a hobby robot: a small 4WD skid-steer chassis (19 x 14 cm) with a
pan/tilt head, on a Raspberry Pi 5 running ROS 2 Lyrical in Docker. Everything
ROS-side is in the `rainbow_*` packages under `src/` (see the README table).

The hardware is split across the ESP board and two containers. The Pi host
itself only runs Docker, the Hailo driver/firmware/runtime service
(`hailort.service`) and system config; it runs no ROS. The Hailo container's
compose setup lives in `~/hailo_tappas_ros2` on the host.

| Where | What | In this repo? |
|---|---|---|
| ESP32 board (micro-ROS over `/dev/ttyUSB_ROS`) | Motor PID, head servos, lidar, battery, an IMU | Yes: `firmware/` (our own since 2026-11-26; see its README and DELTAS.md). Keep its topics as a fixed contract |
| `robot` container (this repo) | Everything in `src/`, run by supervisor | Yes |
| Hailo container ([hailo_tappas_ros2](https://github.com/kyrikakis/hailo_tappas_ros2)) | Face recognition and object detection (COCO) on the Hailo, capturing the RGB camera itself | No. Only `hailo_msgs` is built here, to read its messages |

Contracts with the ESP firmware (node `YB_Car_Node`, do not rename): it
subscribes to `cmd_vel` (mecanum wheels since 2026-12-03: `linear.x`, `linear.y`
left and `angular.z`, build option `RAINBOW_MECANUM`; the skid-steer build ignores
`linear.y`, tested with the wheels lifted 2026-11-24), `servo_s1` (pan), `servo_s2` (tilt) and `/beep`, and
publishes `/odom_raw`, `/scan` in `laser_frame`, `/imu` in `imu_frame` (our
firmware: off by default, build option `RAINBOW_PUBLISH_IMU`), and
`/battery` (UInt16, volts x 10, 1 Hz; the owner's pack runs ~6.9-8.0 V). The ESP's IMU is mounted wrongly and
unused; the EKF fuses `/odom_raw` with the BNO055 (`/bno055/imu`, `imu2_frame`).
Our firmware adds `/esp_firmware` (latched version string), `/wheels`
(Int32MultiArray, best effort, only while driving: per wheel LF, LR, RF, RR the encoder
count, PID output (+-200 = full power), target and heat-guard heat, then the lockout
state; `odom_raw` averages each side,
which hides a dead wheel), `/motor_load` (Int32MultiArray, best effort, every 5 s:
per wheel ms driven, ms at >= 90 % output, ms cut by the stall guard, cuts, all
since boot; `motor_load` in rainbow_drivers keeps the totals), the `pwm_test` parameter (fixed duty
straight from the ESP on the wheels `pwm_test_mode` picks, 15 s at most), the motor
settings as live parameters (stall guard, heat guard, lockout, `motor_max_mv`, the
calibration `wheel_circumference_um` / `half_track_mm` / `mecanum_k_mm` /
`lateral_scale_pct`, `wheel_order`, and `kinematics`: 0 skid-steer, the default and
what Nav2 drives, 1 mecanum while the phone page's strafe toggle is on, via
`/esp/kinematics_request`, lapsing to skid-steer 5 s after the last request;
`/esp/kinematics` latched says which; lost at an ESP reset: `esp_config` in rainbow_drivers sets them from
`rainbow_bringup/config/esp.yaml` on every connect; see `firmware/README.md`), `servo_goal`
(`rainbow_esp_msgs/HeadServoGoal`: the head node's moves, run on the ESP; the
package is compiled into micro-ROS by `firmware/build.sh`), the
`lidar/enable` service (SetBool: MS200 standby / run; standby stops its motor)
and the parameter `lidar_speed_hz` (5-15 Hz; keep the sensor's 10 Hz: at 15 Hz
~20 % of the 1-degree bins stay empty), both tested on the robot. The lidar is
frugal: the ESP boots it in standby and `lidar_power` (rainbow_drivers, in
`microros.launch.py`) turns it on only while mapping (`rainbow_slam`), while
moving (non-zero `/cmd_vel`) and 30 s after, for 30 s after a pose estimate
(`/initialpose`) or goal (`/goal_pose`), while a Nav2 goal is active (from any
sender, via the actions' status) and 30 s after, or while `/lidar/wanted` is true;
never while `/lifted`. Subscribers to `/scan` (Foxglove, the brain's status) do
not count. No `/scan` at rest is normal. AMCL publishes map -> odom only while it
gets scans; without them the map frame expired and Nav2 aborted its bringup
(every boot) and could not plan goals sent at rest. `map_tf_keeper`
(rainbow_drivers, in `localization.launch.py`) holds AMCL's last transform while
AMCL is silent, and asks for the lidar until AMCL's first one.
Power levels (2026-11-28, the owner's spec): idle = `lidar_power`'s decision,
published on `/sensors/active` (latched); the ToF follows it (camera closed,
~0.25 s to reopen). Asleep = `power_manager` (rainbow_drivers, same launch)
after 5 min without interaction: Nav2's program stopped (supervisorctl; since
2026-11-29, was a lifecycle PAUSE, which kept its ~12 TF listeners decoding /tf:
~37% of a core) and the Hailo's `face_recognition` program stopped over its supervisor socket
(~4 s back to detections); voice, base, brain and web stay on. Sleep now:
`/power/sleep` (Trigger), called by the page's 💤 button (it turns that page's
camera view off first), "go to sleep" / "good night", the agent's `sleep` skill,
and the brain after `idle_sleep_s` (120 s) with no move, look, person in view,
voice, command or `/power/interaction`. Interaction is
`/sensors/active`, the wake word, an utterance, or `/power/interaction` (the
web page's commands and camera view, the agent's skills). The brain waits for
`/power/state` "awake" before a move, photo or tracking; a `/goal_pose` sent
while asleep is resent once awake. It only turns back on what it turned off
(marker in `/data/rainbow/power/asleep`, so a restart while asleep wakes).
Build with `firmware/build.sh` (Docker, Mac or Pi), flash, back up or restore on
the Pi host with `firmware/esp.sh`. The stock firmware's whole-flash backup is in
`~/esp-backup/` on the Pi host (not in git); restoring it was tested.

## How it runs

- Appliance style: the Dockerfile copies the repo into the image and builds it,
  so a power-on is a clean deployment. This is deliberate; do not bind-mount
  the repo. The image is built from the **Pi host's** checkout, not from inside
  the container.
- Supervisor runs nine of its eleven programs from `supervisor/rainbow.conf` (not
  `rainbow_slam`, nor `rainbow_foxglove`: off since 2026-11-28, the phone remote
  replaces it; `supervisorctl start rainbow_foxglove` when needed), each a
  `rainbow_bringup` launch file via `scripts/rainbow_launch.sh`. The micro-ROS
  agent (`rainbow_microros`), the ToF (`rainbow_tof`) and the head
  (`rainbow_head`) are separate programs: restarting the base disconnects
  neither the ESP nor the ToF, and the head can be tuned without touching the EKF.
- Localization is map_server + AMCL (`rainbow_localization`) on a saved map,
  read-only: the one in use on the data volume (`/data/rainbow/maps/`, `active`
  names it; `rainbow_brain.maps`; the repo's `maps/` only seeds an empty volume).
  slam_toolbox (`rainbow_slam`, autostart off) is only for mapping; never run both
  (both publish map -> odom). The mapper (`rainbow_brain/mapper_node.py`, in
  `web.launch.py`, 2026-12-10; the phone page's Map tab) swaps them: a new map, or
  continuing the map in use from its pose graph (`map_file_name` and
  `map_start_pose` in `maps/slam_session.yaml`, so AMCL must be sure), save (image +
  pose graph, the old version in `maps/backup/`, the pose for `pose_keeper`), then
  localization on it and a restart of the brain (per-map places, photos,
  relocalization; restarted beside localization, not after); use (forgets that map's
  saved pose: global localization, and the brain, lost outright, relocalizes after 2 s
  with the lidar woken first), rename, delete (the page asks first; not the map in use).
  Mapping follows supervisor: rainbow_slam running means mapping; a restarted mapper
  asks supervisor before its first `/maps/state` (it once said "not mapping" for 3 s
  and the brain relocalized, turning, on the saved map mid-mapping). While mapping the
  brain does not relocalize or take photos, map goals go without AMCL's "sure", and on
  a new map place trips are refused (another frame). Saved yamls need `free_thresh`
  0.196 (map_saver's): at 0.25 unknown's 205 grey loaded as free, so unexplored space
  was free for the page, AMCL and Nav2 (the first saves, fixed 2026-12-10).
  Auto map (`rainbow_brain.frontiers`, the mapper's explore loop; only it: page goals,
  places and the brain's trips are Nav2's as before): goals at the edges of unknown
  areas over 0.5 m2 (pockets round the robot and under furniture were picked first),
  edges cut into 1.5 m pieces ranked size (up to 1.5 m) / (distance + 1 m) (one edge
  round everything sent it across the house), only through gaps of 26 cm or more, with
  room to turn (20 cm), not within 0.5 m, not at cost >= 50 on Nav2's global costmap
  (the ToF's obstacles; read only while exploring), each planned first
  (compute_path_to_pose: no path, skipped in seconds), given up when 15 cm no closer in
  20 s (90 s at most), reached within 0.35 m at any heading (its own tree,
  `navigate_to_pose_explore.xml`, and `explore_goal_checker`; 2026-12-12). Right after New map it waits up to 15 s for SLAM; with nothing in
  reach it drives 0.3 m (up to 3 times) in the most open direction on the map (Nav2's
  spin there, then drive_on_heading, both costmap-checked; up to 3 directions, then a
  10 cm back-up when it could turn to none: straight ahead only failed at once when it
  started facing something, 2026-12-12), then 0.5-1 m moves towards the unknown; each goal is logged (`auto map: goal ...` in rainbow_web's log). 2026-12-19 (it left rooms half done): unknown gaps up to 12 cm between free
  cells count as free (a far area seen through a gap is a fan of single rays; each strip
  counted as edge, no goal spot fitted in it); edges under 0.5 m are left (slivers at mapped
  rooms' borders); an edge gone for twice is left (under a bed, behind glass); it waits for
  a fresh `/map` after each trip (planned on the old one, the edge it came for looked still
  there); no path to any goal = boxed in, and "start or goal pose are an obstacle" = standing
  in a wall's padding: it moves out and keeps the spots (they were all dropped for good, then
  "done"); a goal turned lethal does not count towards giving up (5 failures in a row); no
  progress while it needs to turn: it turns to the path itself, the long way first (Nav2's
  controller turns the short way only and gave up at a wall); one second look at the spots
  that failed before "done". The mapper runs in rainbow_web (web.launch.py): restarting
  rainbow_web ends a run, mapping goes on.
  slam_toolbox's localization mode was dropped: it adds its scans to the map and damaged it
  whenever it lost track. AMCL starts from the last pose it was sure of
  (`pose_keeper`, rainbow_drivers, in `localization.launch.py`: saved to
  `/data/rainbow/last_pose/<map>.yaml`, deleted on a pick-up); without one, with
  global localization, which settles once the robot drives or turns a little.
- Restarting supervisor programs is fine: the owner restarts them all routinely,
  with no issue so far (2026-11-28), so agents may restart any program a change
  needs. Restarting `rainbow_base` restarts the EKF, which resets the odometry:
  AMCL then needs a pose estimate (`pose_keeper` sends the saved one only when
  localization restarts), and a SLAM mapping session gets scrambled (restart
  `rainbow_slam` right after).
- Nav2 runs composed in one process (`nav2_container`); as separate processes
  its 11 servers cost ~66% of a core idle, composed ~38%. map_server, AMCL and
  their lifecycle manager are composed the same way (`localization_container`,
  2026-11-28; ~19% as three processes).
- `ROS_DOMAIN_ID=20` for the robot.
- The voice node (`rainbow_voice`, program `rainbow_voice`) owns the ReSpeaker
  Lite's microphone (single owner: stop the program before recording from it).
  It reads it with `arecord`; its models are in `/opt/rainbow/voice` (pinned
  downloads in the Dockerfile). Test it without the mic by putting a stand-in
  `arecord` that streams a raw 16 kHz stereo file first on its PATH. It passes
  the mono audio it reads on through a Unix socket (`/tmp/rainbow_audio.sock`,
  `audio_tap`) for the phone remote's Listen button; free while nobody listens.
  The ReSpeaker Lite runs Seeed's USB firmware 2.0.5 (kept on purpose, 2026-12-06):
  both channels carry the same processed audio (checked sample for sample), and its
  noise suppression has no settings. 2.0.6/2.0.7 add nothing for us (2.0.7: reports
  of USB drops). Background voices and the TV reach Whisper as confident speech;
  only a beamforming mic (e.g. the 4-mic XVF3800) would cut them.
- Greek (2026-12-09): Whisper detects English or Greek per utterance (another language
  detected: the conversation's, so a one-word "Ναι" stays Greek); Greek is translated into
  English by the chat model for the agent (its guards, name/place grounding and yes/no checks
  are English), which is told to reply in Greek. The speech node speaks text with mostly
  Greek letters with `voice_el` (`mb-gr2`, apt `mbrola-gr2`) at `speed_el` 110 (English 120). Wake words and Vosk commands
  stay English. The phone's talk speaks Greek as Whisper wrote it.
- The brain's link to the Mac agent (`agent/`) is a WebSocket on port 8766;
  its token is `/data/rainbow/link_token` (`rainbow-agent pair` copies it).
  `agent/tests/test_link.py` runs both ends against each other on the Mac.
- Data the robot writes at runtime (maps, places, the link token) lives on the
  `rainbow_data` Docker volume at `/data/rainbow`, never in the image or `maps/`.
  Places, photos and the saved pose are per map (`places/<map>.yaml`,
  `keyframes/<map>/`, `last_pose/<map>.yaml`; the map is the active one,
  `maps/active`): a new map needs new places. The repo's `maps/home_live` only seeds an
  empty volume.
- All measurements live in `src/rainbow_description/urdf/dimensions.xacro`
  (measured values are marked). Nav2's footprint in `rainbow_bringup/config/nav2.yaml`
  must be kept in sync with it by hand.

## Working on the live robot

The code you edit is the code the robot runs. Lessons learned:

- **Test new nodes on another ROS domain** (`ROS_DOMAIN_ID=77`) so they cannot
  command the real robot or clash with its TF.
- **Never stop processes by name pattern** (`pkill -f joint_state_publisher`
  also kills the robot's own). Stop test processes by PID. `setsid` forks, so
  `$!` after it is not the node's PID.
- **Hardware is single-owner**: the I2C eyes, BNO055 and the ToF camera can only
  be opened by one process; test their nodes by restarting the supervisor
  program, not alongside it.
- After building a new message type, restart `rainbow_foxglove`: the bridge keeps
  the interface library it loaded at start and cannot subscribe to the new type
  ("typesupport library ... could not be found"), so Foxglove panels stay empty.
- Nav2 can become undiscoverable to anything started after it (2026-11-25, after
  `rainbow_base` and `rainbow_foxglove` were restarted): it keeps working on the
  topics it already has, but `ros2 node list` shows none of its nodes, its topics
  (`/local_costmap/voxel_grid`, costmaps) have "no publisher", and Foxglove panels
  stay empty. A Fast DDS shared-memory error (`RTPS_TRANSPORT_SHM ...
  open_and_lock_file failed`) points to a stale lock. Restarting `rainbow_navigation`
  brings it back. Seen again 2026-11-28 with one Nav2 process and no SHM error:
  after a restart of `rainbow_web`, its goals on `/goal_pose` never reached Nav2
  (`ros2 action info /navigate_to_pose`: 0 servers); restarting Nav2 fixed it. A cause found the same day: restarts left the old process
  running. Supervisor signals the program's group; `ros2 launch` exited at once
  while the Nav2 container ignored SIGTERM, so supervisor saw the program stopped
  and never sent SIGKILL. Two Nav2s with the same node names: every trip failed
  with "navigation is not running". `scripts/rainbow_launch.sh` now stays in
  front until its whole group is gone (SIGINT to launch, then SIGTERM/SIGKILL to
  what is left, by process group). Programs started before that change still
  leave their old process once on their next restart: check with
  `ps -eo pid,pgid,etime,args | grep [n]av2_container` and stop extras by PID.
  Seen again 2026-11-28 23:00 with one Nav2 process: its Fast DDS sender thread
  (`dds.asyn.0.0` in `top -H`) at 100% of a core and its discovery sockets
  (UDP 12400/12450) with full, unread receive queues, right after the first goal
  with the phone page's new voxel layer on (Nav2 was falling behind during that
  goal: stale ToF, planner at 3.2 Hz, map -> odom 1.3 s old). Suspected cause, not
  proven: a slow reliable reader (rainbow_web, Python) of Nav2's big display
  topics (`/local_costmap/voxel_grid` at 10 Hz, the 312 KB global costmap); the
  page now reads them best effort. Foxglove's layout reads the same topics.
- rclpy's `MultiThreadedExecutor` rebuilds its wait set in Python over all of a
  node's entities on every wake-up. The brain (~70 entities: action clients and
  servers, services) took ~23% of a core just receiving `/tf`, the IMU, `/cmd_vel`
  and `/odom_raw`. Frequent topics go on a second small node with its own
  `SingleThreadedExecutor` thread (the brain's `brain_inputs`); its main thread
  then idles at ~1%.
  Never create and destroy subscriptions at runtime on a node spun by a
  `MultiThreadedExecutor`: another of its threads may be putting it in a wait set, and
  rclpy's InvalidHandle ("destruction was requested") kills the node. It killed the
  brain on 2026-12-10 (a one-off `/scan` subscription while relocalizing), and the
  launch stayed up with the tracker alone, so supervisor showed RUNNING. Scans now come
  from `brain_inputs`' permanent raw `/scan` subscription, the camera through a `Tap`
  (`rainbow_brain/tap.py`: its own node and single-threaded executor, subscribing only
  while wanted, made and dropped on that thread), and the brain node respawns.
  Nav2's actions are called over their services only (`goal_client.py`):
  an rclpy ActionClient decodes every feedback message of every goal, and
  bt_navigator sends navigate_to_pose feedback each BT tick (10 ms, 100 Hz).
- The first `colcon build --symlink-install` of a package in a container (one the image
  built as a plain install) changes how Python finds it: the new environment adds
  `build/<package>` to PYTHONPATH, which launches started before do not have. A node of
  that package respawned inside such a launch then dies at start ("No package metadata
  was found for rainbow-drivers": the eyes, 2026-12-23). Restart the programs that run
  the package's nodes (a fresh launch is fine). rainbow_drivers got it on 2026-12-23:
  base and localization were restarted then; head, microros, tof and navigation still run
  from before (fine until one of their nodes dies; navigation restarts at every wake).
- `supervisorctl tail` can fail on non-UTF-8 log output; read
  `/var/log/supervisor/<program>-stdout*.log` directly.
- **ROS params files** (`config/*.yaml`) must only have node names at the top
  level: YAML anchors defined as extra top-level keys make every node fail to
  start. Validate a params file by starting one real node with it on domain 77.
- **Camera device numbers change between boots**: the CSI ports' `/dev/video*` follow
  their probe order. The ToF was `/dev/video8` until the boot of 2026-12-18 gave it
  `/dev/video0` (the RGB camera took 8): the ToF opened the Hailo's camera and failed
  over and over, the collision monitor had no `/tof/obstacles` ("invalid source") and
  zeroed every command, so auto map's turns and back-up all timed out. The node now finds
  its camera by the sensor's name (`camera_index` -1, `camera_sensor`,
  `rainbow_drivers/camera_find.py`, from the media controller; the container has no
  `/sys/class/media`). The Hailo's libcamera keeps the ToF's `/dev/mediaN` open after failing to
  register it; harmless (the ToF opens anyway). A ToF dying inside its launch leaves
  supervisor at RUNNING: read its log.
- The ToF publishes with sensor-data QoS (best effort); subscribers must match.
  The sensor has no frame-rate control (always ~30 fps), so `frame_rate` is
  applied by skipping frames. Its range is in mm (2000 or 4000; we use 4000)
  and only accepted after `start()`. The node costs ~37% of a core (2026-11-28,
  no subscribers): ~25% is the SDK's capture thread (`analysisFrame`), the rest
  our Python (capture loop ~6%, executor ~5%; the events executor saves ~3%).
  Nothing on the SDK side reduces its part (tested 2026-11-28, pip 0.1.21 and
  0.1.24 alike): FRAME_RATE is rejected at every value (1-120, before and after
  `start()`, auto frame rate off); SKIP_FRAME / SKIP_FRAME_LOOP drop delivered
  frames but the SDK still uses ~16-20% with none delivered; fetching only the
  frames we use changes nothing. The pip package bundles its own copy of the
  SDK; the apt libraries (0.1.24) are used only by C/C++ code. The SDK is
  closed (binaries only; Arducam's GitHub repo holds examples). A C++ node
  would save only our ~10%; only `stop()` saves the SDK's part.
- **I2C bus 1** (header pins 3/5) is shared by the eyes (HT16K33, 0x71, on 3.3 V)
  and the BNO055 (0x28, pins 17/25). The eyes dropping off the bus ("not answering
  on I2C", display off when back) and BNO055 read errors at the same moments were
  the eyes' ground on the wrong header pin (found 2026-11-28). The eyes node
  survives the errors and turns the display on again every 2 s.
- **ESP connection**: if `/scan`, `/odom_raw` and `/battery` stop, the ESP's CP2102
  USB serial chip may have locked up (`dmesg`: `cp210x ... failed set request`).
  It is powered by the Pi, so a battery reset does not clear it; re-enumerate it:
  `echo 0 > /sys/bus/usb/devices/3-2/authorized; sleep 2; echo 1 > .../authorized`
  (the USB path was 1-2 before; check `cat /sys/bus/usb/devices/*/product`).
  The agent reconnects by itself. Switching to a new image (`docker compose up
  -d`) restarts the agent: the CP2102 locked up ~2 min later, and after
  re-enumerating, a restart of rainbow_microros plus an ESP board reset brought
  the ESP back. Nav2 started meanwhile without a `map` frame (no lidar) and
  aborted its bringup ("Action server is inactive. Rejecting the goal."):
  restart rainbow_navigation once the ESP is back. Restarting `rainbow_microros`
  is fine with our firmware: it notices the agent is gone, stops the motors and
  reconnects within ~10 s (tested 2026-11-26). The stock firmware needed a board
  reset (with the agent running).
- The micro-ROS agent is patched (`patches/micro-ros-agent-graph-off.patch`,
  applied in the Dockerfile): its graph manager, which mirrors the whole ROS
  graph for clients built with `RMW_UXRCE_GRAPH` (our firmware is not), starts
  only with `MICRO_ROS_AGENT_GRAPH` set. It rebuilt the mirror ~73 times a second
  at rest: ~19% of a core for the agent, 2.3% without (2026-11-29). The running
  container got it by a rebuild of `micro_ros_agent` in `/uros_ws` (the old
  binary is beside it as `micro_ros_agent.old`).
- The ToF is in both costmaps (STVL). The node does the floor filtering and
  publishes `/tof/obstacles` (1.2-16 cm above the floor within 1.0 m, 2.5-16 cm
  beyond; Nav2 marks only from this; 1.2 cm catches a desk foot on the hard floor
  beside the carpet, which reads only ~2 cm above the carpet; 1.0 m since 2026-12-08:
  the desk leg's foot tip at 0.87 m read 1.3-2.8 cm and was missed, its top and the
  shiny chair mat give no return, the mat's few returns read below the floor), after
  dropping flying pixels and the image edges. The costmaps and the collision monitor take
  its points from 0 cm (2026-12-09: their own 1-2 cm cut on the raw height dropped ~40 %
  of a desk foot's points, raw 0.6-2.2 cm, and hid it from the collision monitor; the
  foot's glossy chair mat mirrors it below the floor, which the node ignores). The floor test is levelled with the BNO055's roll/pitch (relative to a
  5 s average) and measured from a floor plane fitted in each frame (the robot
  resting tilted on a carpet edge made the floor read ~1.5 cm low, hiding a
  3-4 cm desk foot), and obstacle pixels need half their 5x5 neighbourhood to be
  obstacles too (floor specks were marked as ghosts). Frames have no SDK
  timestamp: they are stamped on arrival minus `latency` (0.04 s, estimated);
  late stamps smeared obstacles into ghosts while turning. Clearing uses
  `/point_cloud`, 0.06-1.5 m in the central ~90% of the view (matching the edge
  crop), where voxels fade within ~2-3 s (`decay_acceleration` 2.5, 2026-12-13: at 5
  a desk foot's tip, at the 1.2 cm cut, blinked out as the robot came; at 1 ghosts
  blocked the controller); out-of-view voxels fade after 30 s.
- Narrow passages: footprint padding 0 in the local costmap; the controller checks
  collisions with the footprint (it collides only where the footprint touches an obstacle
  cell). The global costmap (planner) pads 3 cm (2026-12-12): Theta* keeps the centre
  only out of the inscribed zone, so at 0 the side passed a desk foot at 0-3 cm, inside
  the ToF's error, and hit it every other trip. It updates at 3 Hz and the tree replans
  at 2 Hz (were 1 + 1: a foot seen ~0.5 m ahead reached the path ~2 s later). Planner inflation 0.35 m / factor 6 keeps paths off walls in
  open space; controller 0.20 m / factor 10 does not fill gaps. A 28 cm gap
  passes. Centre-only checking made it scrape the bed.
- Planner: Theta* (any-angle). Smac 2D's 8-direction grid turned straight
  corridors at odd angles into a bend that smoothing made a curve. Theta*
  checks its lines along the centre only, so paths can pass close to corners;
  the controller's footprint check and the collision monitor catch that. Its
  path poses have no frame_id, which Foxglove rejects: view `/plan_viz`
  (republished by `plan_viz`), not `/plan`.
- Mecanum wheels (60 mm, 28 mm wide, fitted 2026-12-03; the rubber-wheel notes
  below are history unless they say otherwise): the firmware gives each wheel its
  own speed (`kinematics.c`, k = half wheelbase + half track 0.126 m, from the
  owner's ~15 cm outer width estimate) and `/odom_raw` reports sideways speed,
  which the EKF already fuses (vy). Nav2 stays non-holonomic on purpose
  (`velocity_smoother` vy limits 0, graceful controller): a sideways move is as
  blind as reversing (the ToF sees only +-24 deg ahead). Sideways moves are
  teleop only: the phone page's strafe toggle (the drive stick's left/right, off
  on every load, `max_lateral` 0.15 m/s). The watchdog's tight-arc rule is off
  (`min_inner_ratio` 0) and `angular_gain` 1.0, both unmeasured on these wheels.
  A cut wheel (stall guard) holds the other three: three mecanum wheels push
  the robot sideways or round.
- Turning: commands reach the gyro ~0.3 s late (recorded) and the robot turns
  at ~90% of the commanded rate (65 mm wheels, motor PID 3.0/0.6). On
  2026-11-29 it turned at only ~20-30% and arcs to the left came out nearly
  straight: the motors were worn out (see Motors below and Open work). The velocity
  watchdog multiplies turn rate by `angular_gain` 1.1. The controller is Nav2's graceful controller: it turns
  in place with speed proportional to the angle left
  (`rotation_scaling_factor` 0.6), so it slows into the heading. `beta` 0.1
  (default 0.4 crawled in every curve) and in-place turns only above ~46 deg
  (`initial_rotation_tolerance` 0.8; 0.5 stopped at every corner). MPPI was
  dropped: with the rotation shim it ping-ponged around every heading, alone it
  drove in circles. Regulated Pure Pursuit was tried and dropped: steady, but its
  in-place turn never slows near the heading and overshot a lot.
- Spins in place shake the whole robot at ~12 Hz (65 mm wheels, 2026-11-27;
  BNO055 at 50 Hz: mostly sideways, ~1.3 m/s^2). It is mechanical, the tyres
  catching and letting go as they scrub sideways: the frequency stays the same
  at 1.0 and 1.5 rad/s (so not the tread), and the stock PID gains give the same
  12 Hz, stronger. The turn rate itself is steady (+-6-9 %, on target). Do not
  chase it with the motor PID; softer or smoother tyres would help.
- Motors: Yahboom 310 encoder motors, 1:20, 7.4 V, 0.4 kg cm rated, 450 rpm
  (13-line Hall encoder x4 x20 = the firmware's 1040 counts per wheel turn). On
  the 65 mm wheels that is ~0.12 kg of push per wheel at rated torque, ~44 %
  less than on the old 45 mm wheels: skid-steer spins (tyres scraping sideways)
  need far more, so spins run them at or past stall. By 2026-11-29 three were
  worn (free speed in the air at 100 % duty, `pwm_test`: left front 1.71 m/s,
  like new; left rear 1.0, right rear 0.93 and sticky, right front 0.31; the
  battery held 7.8 V, every port gave 7.8 V unloaded, a swap test showed the
  weakness follows the motor, windings all 3.5-6 Ohm; same weakness on the stock
  firmware): likely the carpet stalls before the tape (below), Nav2's recovery
  spins, and stalled spin tests by an agent (~15 x 3 s at full power, 11-29).
  The firmware's stall guard (`stall_guard.c`, since 11-29) cuts a wheel that
  sits at >= 90 % output turning < 0.02 m/s for 1 s, rests it 2 s, then retries.
  `motor_load` (rainbow_drivers, in `microros.launch.py`, since 11-29) keeps each
  wheel's time driven, at full power and cut in `/data/rainbow/motor_load.yaml`
  and logs one line per drive (a warning at >= 20 % full power or any cut).
  **Never run spin or stall tests that hold a wheel at full power; watch
  `/wheels` and stop at the first stall.**
- Thick carpet stopped spins in place (2026-11-28, recorded at 7.8-8.0 V):
  1.31 rad/s commanded, the wheels reached 25-50 % of it (PID saturated, full
  power) and the gyro read 0.03-0.5 rad/s, sometimes ~0: the tyres dig into the
  pile instead of sliding. Not software, not the battery, not the runaway guard
  (the wheels never stopped). One layer of smooth (PVC) tape round all four
  tyres fixed it. Tape all four alike: tape on one axle moves the turning centre
  off `base_link`. Re-check `angular_gain` and hard-floor braking with the tape.
- Rubber wheels only: tight arcs (inner wheels below `min_inner_ratio` 0.15 of the outer) become
  turns in place in the velocity watchdog: pivoting on one side scrubs both
  sides and the wheel odometry reports motion that did not happen. At 0.3 slow
  curves stopped too often.
- Nav2's collision monitor (approach mode, footprint, lidar + `/tof/obstacles` + the
  local costmap's ToF voxels, `/local_costmap/voxel_grid`, since 2026-12-13: the live
  ToF lost a desk foot once it left the view or came under the nose, and the robot drove
  into it; a ghost voxel under the robot can hold it until it fades, seen once for ~7 s)
  slows Nav2's commands so the footprint stays >= 1.2 s from a collision, then
  stops. It acts after the velocity smoother, so the soft normal braking (0.8
  m/s^2) cannot delay an emergency stop. Teleop does not pass through it.
- Nav2 does not drive backwards (`allow_backward: false`): nothing sees low
  obstacles behind. The only exception is the recovery in
  `rainbow_bringup/behavior_trees/`: a nudge forward (8 cm, costmap-checked, fails
  at once when blocked), spin left 35 deg, spin right 70 deg, then back up 10 cm
  at 5 cm/s (small moves since 2026-11-29: the 90 deg spins took 5-7 s each). The
  navigate_to_pose tree does not re-plan within 0.4 m of the goal
  (`goal_reached_tol`) while the path stays valid: each new path reset the
  graceful controller's "only rotate" latch and it dithered at goals for
  minutes. The recovery spins use `free_spin` (a second behavior server,
  `free_spin_server` in nav2.yaml): no collision check and past the smoother and
  collision monitor, so an obstacle at the nose (the owner's case: obstacle in
  front, free to the sides and behind) cannot keep the robot from turning away;
  the corners may scrape it. The back-up keeps its costmap check. With its nose within ~2 cm of an obstacle the 19 x 14 cm footprint's
  front corners (12.2 cm from the centre) hit it turning either way, and the
  ToF's 30 s memory keeps it after a costmap clear (blind zone).
- Frames and IMU are verified: base_footprint -> base_link is a fixed joint, so
  mixing them across configs is fine; the BNO055 remap (P2) is right on all axes.
  Wheel odometry over-reports rotation ~16% (skid-steer slip); the EKF takes
  only forward/sideways speed from the wheels and only the yaw rate (gyro) from
  the BNO055, with no rejection threshold on it. Not the BNO055's absolute yaw:
  its NDOF fusion follows the magnetometer, which the motors disturb (a spin of
  +61 deg by the gyro and a lidar scan match read +169 and slid 100 deg more
  after the stop, 2026-11-29); AMCL followed it and was lost. Since then AMCL
  matches the gyro and scan match within 1-3 deg in spins. Roll and pitch (ToF
  levelling, lift) come from gravity and are fine.
- Wheel slip (rugs grip the robot, wheels keep turning) fuses or rotates rooms
  in the SLAM map. A lidar-vs-wheels "slip guard" was tried and dropped: its
  crude lidar estimate zeroed real motion and broke the map in straight lines.
  Do not loosen SLAM's trust in odometry (`distance_variance_penalty` 0.3,
  search 0.8 m) either: tried twice, it made wrong matches and worse maps.
  Wrong loop closures folded two rooms together (2026-12-12, twice: each within
  seconds of the Ceres solver's first line in rainbow_slam's log, the map frame
  jumped). Loop closure is stricter since (2026-12-13): search window 3 m (was 8),
  chain 15 scans (10), responses 0.5 / 0.6 (0.35 / 0.45). Still folding: turn
  `do_loop_closing` off (the gyro keeps drift small in a house).
- The lidar has no per-point timing; scans taken while turning are bent, so
  SLAM adds one only every ~29 deg of turning (`minimum_travel_heading` 0.5).
  Do not hold scans back from SLAM: its map->odom TF is stamped with the last
  scan and goes stale, and Nav2 then aborts every goal.
- After an ESP reset our firmware sends the servos no pulse until the first
  command (the stock one jumped to its default pose); the head node resends the
  pose every second so the head (and the calibrated ToF) return.
  Do not move the head without the owner watching.
- ToF calibration: `scripts/calibrate_tof.py` (robot facing clear floor, head
  centred) gives the FOV and the mount pitch/roll. Current values: FOV 48.5 x
  39.3 deg (in base.launch.py; the spec's 64.3 x 50.4 is wrong), pitch +2.6 deg,
  roll -2.2 deg (dimensions.xacro). Floor then reads within ~1-2 cm to 1 m.
  The ToF sits in the same head mount as the RGB camera, 8 cm apart: its URDF
  link is that mount, with no fitted shift. A shift fitted against the lidar
  (`tof_dx` -0.085 m, `tof_yaw` -1.5 deg) put the sensor 8.5 cm back inside the
  head and was removed (2026-11-22): it had gone stale (wall 5 cm too close,
  3.8 deg off). Without it the ToF reads a wall ~3 cm farther than the lidar; a
  range error belongs in the ToF data, not in the mount. Not with a range
  offset (`range_offset`, kept at 0) either: that also lifted the floor ~3-4 cm
  and filled the costmaps with ghosts. `obstacle_range_offset` (-0.05 m, 2026-12-09)
  pulls only the published obstacle points nearer, after the floor test: against
  the lidar the ToF read ~5 cm far at 0.7-1.3 m, and the robot hit the desk foot
  it had marked.
- With the ESP board off there is no odometry or lidar, so SLAM and Nav2 start
  but cannot do anything useful. Do not read that as a failure.
- The Hailo container's supervisor socket is reachable from here at
  `/proc/<its supervisord pid>/root/run/supervisor.sock` (this container shares
  the host PID namespace).

## Conventions

- `main` is the finished robot. New work happens on a branch per feature (the brain,
  steps 1-7 of `docs/brain.md`, our own ESP32 firmware, the 65 mm wheels' fixes, the
  head's pan sign, the lidar on pose estimates and goals (`test-run`) and the phone
  remote (`mobile-web`) are merged; `test-run`, the working branch since 2026-11-28,
  was merged on 2026-12-03 and work continues on `main` since, the owner's choice);
  do not merge a feature branch to `main` or suggest merging until the owner says so.
- Python nodes: ament_python, one node per module, `ament_flake8 --linelength 100`
  clean. New services go in `rainbow_interfaces`. Keep the old topics
  (`/head/*_rotation`, `/eyes`, `/speech/*`) working.
- Pin anything cloned or pip-installed in the Dockerfile (pins are `ARG`s at
  the top). Pin pip dependencies that can break things too, not only the
  packages you asked for: an unpinned Adafruit-Blinka upgrade once broke the
  eyes. Ubuntu/ROS apt packages are the exception, with `apt-get upgrade`
  kept on purpose.
- The README is curated: change it only to keep it correct, never pad it.
- Tags: `v0-legacy` is the robot before the refactor; `v1.0.0-rc.1` (on `main`,
  2026-11-26) the refactored robot with the brain, pre-production;
  `v1.0.0-rc.2` (2026-11-26) adds our ESP firmware, head moves run on the ESP,
  playful pick-up / put-down and the brain's CPU fix; `v1.0.0-rc.3`
  (2026-11-27) the 65 mm wheels: right encoders fixed, motor PID retuned (live
  gains), `angular_gain` 1.1, URDF ride height; its image does not build
  (colcon picked up `firmware/`), `v1.0.0-rc.4` (2026-11-27) is rc.3 with
  `firmware/COLCON_IGNORE`; `v1.0.0-rc.5` (2026-11-28) adds the phone remote
  (`rainbow_web`), the lidar on pose estimates and goals, `map_tf_keeper` and the
  Pi at stock 2.4 GHz; `v1.0.0-rc.6` (2026-12-03) is `test-run` merged (stall
  guard, `/motor_load`, power levels, `bno055_lean`, `pose_keeper`); `v1.0.0-rc.7`
  (2026-12-03) the mecanum wheels (branch `mecanum`); `v1.0.0-rc.8` (2026-12-05)
  the phone remote's H.264 camera over plain HTTP (MSE); `v1.0.0-rc.9` (2026-12-06)
  "Sharp" as H.264 too, every camera frame (reliable), a steadier player. `v1.0.0-rc.10`
  (2026-12-06) the agent ending conversations, "stop" stopping everything, callers
  greeted by name, two faces, no trips from a rough position, the child wake word
  models, the Whisper confidence filter. `v1.0.0-rc.11` (2026-12-06) "forget me" /
  "delete my name", greetings once an hour per person (`people.yaml`: who was here
  and when), the agent knowing the date and time, strangers asked and faces saved
  only when whole in the picture; with hailo_tappas_ros2's gallery fix (delete
  forgets every view, `forget-face`, merged). Tag releases
  `vX.Y.Z` (`-rc.N` before production); the firmware's version is `git describe
  --tags` (`firmware/build.sh`), shown on `/esp_firmware`.

## Pushing from the container

The Pi host's checkout fetches over HTTPS (the host has no GitHub key) and
pushes over SSH; the image copies that `.git`, so the container inherits both.

The container has no SSH keys; VS Code forwards the laptop's agent, which holds
a work key and the owner's personal key. Pin this repo to the personal one
(lost on every container rebuild):

```
ssh-add -L | grep 'kirikakis@gmail.com' > ~/.ssh/id_ed25519_personal.pub
git config core.sshCommand "ssh -i ~/.ssh/id_ed25519_personal.pub -o IdentitiesOnly=yes"
```

## Open work

Keep this list current: when an item is done, remove it in the same commit;
when new work comes up, add it here.

- New motors (fitted 2026-12-07, four 310 1:20; the worn ones: see Motors above).
  Done 2026-12-07: `motor_load.yaml` reset (old one beside it, `.old-motors-2026-12-07`);
  in the air at 70 % duty all four turn forward, 0.45-0.53 m/s (M2 left rear ~10 %
  slower than the mean: check it turns as freely by hand); the firmware's new guards
  (heat, lockout, 7.4 V cap; `esp.yaml`) built, flashed and seen working on the robot.
  Floor tests the same day (owner away, lidar-gated, `~/esp_rig/` on the Pi host:
  `rig.py`, scan matching against the gyro and `/odom_raw`): forward/back roll from
  ~60-62 % duty; the PID tracks 0.03-0.3 m/s within ~2 % at outputs of only 25-50 of
  ~165 (no stall risk at low speed); ~8 mm is lost at each change of direction
  (gear/roller play); calibration: see Mecanum wheels below. The BNO055 over-reads rotation by ~3.5 % (two turns,
  gyro vs scan match): the EKF's yaw rate too. Still to do: the PID and `angular_gain`
  (1.0; the ESP now turns at the commanded rate on carpet) on a hard floor, then the
  navigation test (place to place) to see the goal and recovery changes of
  2026-11-29 work end to end (deployed, never seen finishing a goal). Turns in place
  are commanded at least 0.6 rad/s (`v_angular_min_in_place`). AMCL fell ~0.7 s
  behind while driving (controller `transform_tolerance` 1.0 s now): check its CPU
  (`max_particles` 5000). Consider a gyro scale in `bno055_lean`.
- Mecanum wheels (2026-12-03): the two rear wheels were on the wrong sides (likely
  since the motor change of 2026-12-07): each side's pair had the same roller hand
  (1122), so on the kitchen tiles, where the rollers roll, skid-steer turns strafed
  (commanded 90 deg: 22-73 deg and ~30 cm sideways; straight runs were clean). Found
  2026-12-08 (`~/esp_rig/` p23-p26: a fit of all 16 layouts, then mecanum with 1122 turned
  cleanly) and fixed the same day by swapping the rear wheels: seen from the side, left
  front `\`, left rear `/`, right front `/`, right rear `\` (diagonals alike); the
  firmware's 1221 is this. The owner saw mecanum (strafe) work after the swap. Tiles test after
  the swap (p27): skid-steer spins 93 deg with 1-1.6 cm drift (odometry read 77: on tiles
  half track ~136 at circumference ~188), straight 22 cm with < 1 cm sideways (true/odometry
  1.04-1.06: circumference ~188 mm, nominal, vs 179 on carpet), mecanum spins likewise
  clean, strafe 8.4 / 9.1 cm for 8.4 / 8.7 by odometry (`lateral_scale_pct` 100 fits).
  esp.yaml keeps the carpet values (179 / 156): one value serves all floors; the EKF
  takes yaw from the gyro, so only distance (~5 % short on tiles) and turn speed (~20 %
  fast on tiles) differ. Still to do: re-check the carpet's 179 / 156 and whether it strafes there (the
  2026-12-07 "rollers do not roll in the pile" was measured with the wrong wheels), the outer width (footprint) and ride
  height. The house has no open floor: calibrate with short retraced moves (`~/esp_rig/`).

- Skid-steer from here on (the owner's call, 2026-12-07: Nav2 and the robot drive
  skid-steer, mecanum only for teleop). Done 2026-12-07: `kinematics` and
  `half_track_mm` are live ESP settings (skid-steer by default, reports no sideways
  speed with a tight covariance: a non-holonomic constraint for the EKF), the phone
  page's strafe toggle switches to mecanum while on; the BNO055's `gyr_factor` 931.5
  (900 over-read rotation 3.5 %; now within ~0.5 deg of the scan match); calibrated
  on the carpet (living room, wall-to-wall, photo-checked): circumference 179 mm,
  half track 156 (165 turned at 1.02-1.08 of the command). The owner's Nav2 test run
  that day: "much better with the new wheels". Still to do: check 179 / 156 on the
  hard floor by the kitchen (little space; not reached: no Nav2 trip without the
  owner), and decide per floor.

- Drive test with the ESP on (teleop, head directions, lidar/odometry, Nav2
  in a small room). The image rebuild of the refactor is done.
- ToF blind zone: ~20-25 cm in front of the nose and outside +-24 deg to the
  sides (head level); obstacles there are only known from memory (30 s). A
  head tilt down would shrink it; try step by step with the owner watching.
- Brain and voice (`docs/brain.md`, in `main`): steps 1-3 built and tested
  on the Pi on domain 77; the image is rebuilt (2026-11-24, not yet switched to:
  the running container got the voice changes by git pull) and speaking was
  tested with the owner. Still to do: driving through the link with the owner
  watching. The trained wake words (`training/wakeword/`, data on the training
  laptop's `rainbow_wakeword` volume) are on the robot: "hey Rainbow"/"Rainbow" works well for the owner (far
  better than "hey Jarvis"), "stop" scored 0.5-0.9 (threshold 0.7; off since 2026-12-10), "hey
  Robot"/"Robot" is not heard (under 0.3; low priority). To improve them: retrain
  with the robot's own noise as background (lidar hum + fan; see
  `training/wakeword/README.md`), then household recordings. Memory and
  photos/faces (steps 5-6) are built; face recognition is on again (2026-11-25).
- Head controller (`docs/brain.md` step 7, in `main`): built and
  tested on the Mac (motion profile unit tests; the node in a `ros:jazzy`
  container on domain 77; agent eval 37/37). Running on the robot since
  2026-11-25 (`rainbow_head`, added to the running container by hand with the
  conf from git; the rebuilt image has it). Speed set with the owner watching
  (2026-11-25): glides at 5-60 deg/s all looked jerky (whole-degree servo
  commands, the servos step at each), a quick move (400 deg/s, accel 4000
  deg/s^2) looked best then. With our firmware running the moves (below) the
  default is 60 deg/s (2026-11-26). Still to
  measure: the settle time (estimated 0.2 s + 5 ms/deg;
  measure with the ToF image going still, robot at rest) and `servo_latency_s`
  (0.05 s, estimated). Tracking (`track` skill, tracker node in `rainbow_brain`,
  docs/brain.md "Tracking") tracked the owner on the robot (2026-11-25): face,
  then the body box when no face is visible, still in the quiet zone, back to
  the centre when lost. Standing in front of the robot the face is above the
  head's tilt limit (36 deg up), so only the pan follows. Still to measure: the
  camera FOV and `frame_latency_s` (0.15 s). Later: ToF + camera fusion, the
  distance of what the camera sees, placed in the map.
- Stop means stop following (brain, 2026-12-08, the owner): the stop word, "stop", the
  agent's stop or stop_tracking, the phone's STOP and "Stop following" switch greeting
  people off (saved in settings.json) until "look out for people", "watch me", a track
  request or the phone's "Look out for people". The stop word fired ~15 times on
  2026-12-08 mostly unasked (TV?); it is off since 2026-12-10 (`stop_model` empty,
  the owner: "hey Rainbow, stop" does it better).
- Head while driving (brain, 2026-12-08, the owner: looking around while driving is
  dangerous): any motion on `/cmd_vel` (teleop, anyone's Nav2 goal, recovery spins)
  or a brain move centres the head and stops tracking; no greeting looks, `track` or
  `look` until 3 s after the last motion (`drive_hold_s`). Still to see on the robot:
  a phone drive with someone in view, the head staying centred.
- Greeting people (brain + agent, `docs/brain.md` "Camera and faces"): built
  2026-11-25 (agent eval 50/50), running on the robot since: right after the
  brain started it noticed someone, followed "face" for 21 s and let go, and sent
  face_unknown (the face gallery was emptied that day). Still to see with the
  owner: the greeting by name through the agent, the head tilting up to a
  standing person's face (the 36 deg limit), and that driving takes the head back.
- Pick-up detection (brain, `docs/brain.md` "Modes", `rainbow_brain/lift.py`):
  **on again since 2026-12-10, only while the motors are off** (`update_gated`: no
  motion on `/cmd_vel` and no brain move for `lift_rest_s` 2 s; while moving the IMU
  is ignored, and at rest the detector starts afresh on the new surface). It was off
  from 2026-11-28: turning in place and driving were taken for pick-ups (a full turn
  read "rose 30 cm": the double-integrated vertical acceleration drifts while the
  robot moves). Replayed, that recording (`~/lift-recordings/` on the Pi host) gave
  the old detector a false lift during the turn and the gated one none. Still to see
  with the owner: a hand pick-up and put-down at rest (the phrases, `/lifted`, AMCL's
  global localization, then relocalization at rest without motion), and no false
  lifts over a day. While the motors run: a tilt over 25 deg held 0.3 s (the recorded
  full turn tilted 1.6 deg at most); the BNO055 only (the owner, 2026-12-10): a ToF test
  (the floor seen 8 cm low, `/tof/floor_offset`, still published) took auto map's
  driving for pick-ups three times in 12 s and was removed; a level lift mid-trip goes
  unnoticed. The brain's input
  thread (the IMU at 50 Hz, plus `/tf`, `/cmd_vel` and `/odom_raw`) cost ~9% of a
  core with it on (2026-11-26); moving the detector onto the ESP (board IMU) would
  save part of it.
- Low-battery mode (brain, `docs/brain.md` "Modes"): built 2026-11-25, tested
  on the Mac only (logic unit tests, agent eval). On the robot: check that it
  stops and restarts the programs (supervisorctl from the brain) and speaks;
  a test on domain 77 must set `battery_stop_programs` to [] (supervisorctl
  is not per domain). The sad eyes are on the robot (base restarted
  2026-11-25). The firmware's own low-voltage behaviour is unknown.
- ESP firmware (`firmware/`, in `main`): our own, running on the
  board since 2026-11-26 with the robot stripped (no lidar, cameras, ToF):
  connection, reconnect, `odom_raw`, `imu`, `battery`, `/scan` and the lidar
  commands checked.
  Motor directions and the PID were checked on the floor with teleop against
  the gyro (2026-11-27). Still to check with the owner watching: the servos,
  the scan's orientation once the lidar is on the chassis, the buzzer heard. The 65 mm wheels are on (2026-11-27): the firmware has
  their circumference (204200) and the right encoders' sign fixed (they count
  backward; the right PID ran away and spun the robot), the motor PID retuned by
  driving (Kp 3.0, Ki 0.6; `pid_kp`/`pid_ki`/`pid_kd`/`pid_kf` are live
  parameters on `YB_Car_Node`) and `angular_gain` re-measured (1.1). The URDF's
  heights were measured on the old wheels and are raised by `ride_lift` (1 cm):
  re-measure them, and the outer width (Nav2's footprint) with the new tyres.
  Smooth head motion: on the robot since 2026-11-26 (v1.0.0-rc.1-15): the
  head node sends one `servo_goal` per target (each servo's angle, speed,
  acceleration), the ESP steps the move once per 20 ms servo frame in ~0.11
  deg pulse steps (`servo_motion.c`, checked against `head_motion.py` by
  `firmware/test/test_servo_motion.py`); `esp_motion: false` on the head node
  for the stock firmware. Pans tried with the owner watching: 10-30 deg/s still
  jerky (the hobby servos' ~1 deg deadband), 45-60 better, 90 smoother,
  120-150 not jerky but very fast. Slow glides need servos with
  a smaller deadband (digital, or serial bus servos with feedback). Following
  an emulated face (a 20 s walk and a step aside, the tracker's aiming code
  against the real head) the owner preferred 60 deg/s to 90 and 200: 60 is the
  head's default for everything, the tracker uses it (was 200). Tilt alone not
  reviewed yet.
- Power levels (`power_manager`, the ToF following `/sensors/active`; built
  2026-11-28): still to see on the robot: the ToF off/on with the lidar, sleep
  after 5 min (Nav2 stopped, Hailo off), waking by the wake word, the web page and
  a goal sent while asleep (Nav2 restarted, ~10 s before "awake"); measure the
  wake time. An interrupted pause once left Nav2 half paused (2026-11-28); pauses
  are gone since 2026-11-29 (stop/start instead).
- Phone remote (`rainbow_web`, branch `mobile-web`, built 2026-11-28): a web page
  on port 80, `http://rainbow.local/` (mDNS alias from `pi-files/rainbow-mdns.service`
  on the host). Camera (since 2026-12-23 the Hailo's own H.264, forwarded as it is: see
  "Phase H" below; what follows is the ffmpeg fallback) (the Hailo's `image_bbx`, 15 fps, subscribed reliable: best
  effort lost ~8% of its 225 KB frames, with gaps up to 0.46 s): "Fast" is H.264 at
  640 px (crf 23, ~1.6 Mbit/s, ~21% of a core), "Sharp" H.264 at 1280x720 (~4 Mbit/s,
  ~29%; was the raw JPEG, ~23 Mbit/s, until 2026-12-06), each from an ffmpeg that
  runs only while a page watches in its quality (2026-12-05 at 640 px: ~2/3 of the
  cost is decoding the 720p JPEG). Each page has a 1 s send queue (it skipped to the
  next keyframe at every slow send). Played in the browser with WebCodecs, which
  browsers offer only on HTTPS or localhost, else with Media Source Extensions
  (`static/fmp4.js` wraps each frame in an MP4 fragment; since 2026-12-05, before
  that every browser on `http://rainbow.local/` got the JPEG fallback; frames get
  fixed 1/15 s slots and the player keeps ~0.1 s buffered, speeding up or slowing
  down to stay there: played at the newest frame by arrival time, it drew 5 of 49
  frames Wi-Fi delivered in bunches); a 640 px or
  the full JPEG without either (cv2 in rainbow_web; the Hailo's own process is ~45%
  of a core); benchmark 2026-11-28: the Pi is ~94% busy while Nav2 drives, so the
  encoder competes with it),
  map with lidar/plan/places/costmaps/local voxels (by height) and the goal status (any Nav2 goal), drive and head joysticks, places, goals,
  pose estimate (map goals go through the brain since 2026-12-10, `/brain/goal`, for its
  retries; to `/goal_pose` when the brain is not running) (goals and poses in two steps
  since 2026-12-09: mark the arrow, then Go / Set
  at the top middle), the brain's buttons. Teleop goes to `cmd_vel_stamped` like
  Foxglove's, past the collision monitor (limits `max_linear` 0.60 (Nav2 0.50), reverse a
  third of forward (`reverse_ratio`), turns flipped while reversing like a car, `max_angular` 1.8; the page's Drive top speed slider in m/s, 0.10-0.60). Its Nav2
  top speed slider (0.10-0.60 m/s) sets the controller's `FollowPath.v_linear_max` and the
  velocity smoother's `max_velocity` live, kept in `/data/rainbow/web_settings.json` and
  set again every 10 s if Nav2 restarted with its own (nav2.yaml's 0.50), only once the
  controller and smoother are active (2026-12-13: set during a wake it read back 0.30
  while both drove 0.50). The map's view (rotation:
  two-finger twist or the N button's slider; zoom as metres across the screen's shorter
  side; position, or following the robot) is kept there too, shared by every device. Subscribes only while a
  page is open: ~1% of a core idle; a page on the camera ("Fast", ~15 fps, ~25 KB
  frames) ~11%, on the map (TF in Python) ~7%, both ~20-30%. The camera topic is
  taken raw (`jpeg_from_cdr`) and frames no page can take are dropped first.
  Keep screen on (Robot tab, on by default, 2026-12-09): the Screen Wake Lock needs HTTPS,
  so on http://rainbow.local a tiny looping silent video (`static/keepawake.mp4`) instead.
  HTTPS (2026-12-09, `rainbow_web/tls.py`): the robot's own certificate authority in
  `/data/rainbow/tls` (10 years; keys root-only); a server certificate for rainbow.local,
  localhost and the Pi's home IPv4 (800 days, renewed by itself within 30 days of the end
  or when the address changes). The page is on https://rainbow.local (443); plain http
  (80) serves /ca (install the authority once per phone) and the page too: on http it
  probes https://.../ping and moves to HTTPS only if the browser trusts the certificate
  (else, the first time, it opens /ca, whose "Continue on plain http" is remembered in
  that browser; the System tab's "Use HTTPS" clears it; /?http never moves). Measured:
  AES-GCM 2.3 GB/s a core.
  Speedometer in the top bar's middle (the EKF's `/odom` speed, m/s, 5 times a second to
  visible pages only); beside the drive stick a column of STOP, speed, strafe (2026-12-08).
  The System tab (Pi CPU per core, clock, throttling, memory, disk, Wi-Fi, every
  supervisor program's state and CPU incl. the Hailo's over its socket, the Hailo's
  NPU load and fps per network (HailoRT's monitor files, `/tmp/hmon_files` in its
  container; `HAILO_MONITOR=1` added to its `hailo.conf` on 2026-11-28: the networks
  stayed at 15 fps, chip ~73% busy; no chip temperature: that needs HailoRT's
  library, which the robot container does not have), BNO055
  temperature and calibration, battery trend) costs ~1.5% of a core while open;
  it reads the BNO055's `/bno055/temp` once every 5 s (1 Hz since bno055_lean;
  at the stock driver's 50 Hz a steady subscription cost ~9%).
  The BNO055 runs as `bno055_lean` (rainbow_drivers, 2026-11-29): the stock
  driver's setup, publishing only `/bno055/imu` (50 Hz) and `temp` (1 Hz);
  ~3.5% of a core, the stock node ~9.4% (it built five messages per read).
  Listen (🔊 in the top bar, 2026-11-28): the robot's mic from the voice node's
  audio tap, sent as G.711 mu-law (16 kHz, 128 kbit/s, no encoder process; ~0.01 ms
  per 80 ms chunk on the Pi), played with Web Audio ~0.25 s behind. Not yet heard on
  a phone. Talk through the robot (2026-12-09, needs HTTPS and the agent): hold 🎙️ beside the
  head stick; the phone's recording (16 kHz, up to 15 s) goes to the brain on `/web/talk`,
  then to the agent as an utterance with `relay` true: Whisper only (no model), and the
  robot says the text (`say` with answer true, so even in quiet mode). The ✨ chip is
  green while the agent (AI, Whisper) is connected. Not yet heard on a phone.
  Sticks checked on domain 77 with synthetic touches (20 Hz, zeros on release).
  The ESP was unplugged then (no `/dev/ttyUSB*`), so no drive yet. Still to do with
  the owner: a drive on the phone, the head stick's feel, the page on an iPhone.
- Several faces (brain `faces.Roster`, `switch_face`, `face_joined`; built and
  deployed 2026-12-06: roster unit tests, agent tests, agent eval 76/78 (the two
  failures fail on main too); Hailo `save_face` with `track_id` from
  hailo_tappas_ros2 branch `save-face-track-id`, its gallery tests pass in the
  image build). Still to see on the robot: two strangers (asks whom first,
  `switch_face` turns the head), someone walking in while it learns a name (one
  hello, the face saved is the partner's), the next stranger asked after the
  first is saved.
- Quiet mode (brain `set_quiet`, built 2026-11-29, tested on the Mac only: agent
  tests, command parsing): still to see on the robot: the phone's 🤫 button,
  "be quiet" / "you can talk" recognised by Vosk, greetings and the battery
  warning silent, answers to a question still spoken. Run the agent eval for
  the new cases (be-quiet, talk-again, good-night-is-not-quiet).
- The internet for the agent (2026-12-06: web search, weather, "play <song>"; agent
  `web.py`, guards `wants_search`/`wants_weather`/`wants_music`, brain
  `play_music`, the speech node's music): unit tests with fakes; agent eval 81/87
  (all 9 new cases pass; main scored 70/78 the same day, its failures are face and
  quiet-mode cases); live weather from the Mac works. 2026-12-09: yt-dlp locked and
  installed with the agent's own Deno; songs looked up over IPv4 (YouTube ties the
  stream to the asking address: the Mac's IPv6 gave the robot 403s); a song played on
  the robot's speaker and "stop" stopped it; the Brave key is in
  `~/.rainbow-agent/data/brave_key` and a real search returned results. Still to see on
  the robot: a spoken search answered, music pausing for speech and resuming, and
  whether the music sets off the wake word.
- Base and personas (the owner, 2026-12-23; plan and phases in `docs/personas.md`): one
  base (safety, navigation, power, privacy, identity, an event/action contract) and
  personas on it: the Assistant (today's robot with the Mac agent) and the Creature (no
  agent, chirps, eyes, head moves, owner-only commands). The state before is tagged
  `agent-archive` (local only until the owner validates; then pushed). Phase H done
  (below); phase 0's persona switch done 2026-12-23 (`/brain/set_persona`, the page's
  Robot tab, "creature mode" / "assistant mode"; the creature refuses the agent's link;
  what works without the agent: docs/personas.md); phase 1 (privacy) done the same day:
  no names asked, faces saved only from the page's People section (max 3), "forget me" by
  voice, no keyframes with people (61 of the 452 saved photos have people: list and the
  owner's decision pending, docs/personas.md). Phase 2 groundwork done (chirps made in
  code on `/speech/chirp`, five more eye expressions, both on the page's Robot tab to try);
  the event table in docs/personas.md waits for the owner's approval before wiring. The owner tests the phases later
  (2026-12-23: "move forward, we will test later").
- Phase H, the Hailo's camera outputs (2026-12-23, hailo_tappas_ros2 branch
  `camera-outputs`, image `hailo_tappas_ros2:trixie-dev`, the one before kept as
  `:trixie-prev`: `docker tag hailo_tappas_ros2:trixie-prev hailo_tappas_ros2:trixie-dev
  && docker compose up -d` in `~/hailo_tappas_ros2` goes back; rainbow_web then falls back
  to its ffmpeg by itself, but the brain's photos need `photo_topic` set back to
  `image_bbx/compressed`). After face recognition the Hailo pipeline pixelates every face
  its gallery does not recognise (`cpp/privacy_blur.cpp` in `hailofilter`; on:
  `blur_unknown_faces`), then GStreamer elements make each output only while it has a
  subscriber (valves): `video_640` / `video_1280` (x264enc H.264, CompressedImage format
  "h264", boxes drawn in while the live `video_boxes` is on: the page's Boxes switch),
  `still/compressed` (JPEG, no boxes, 2 a second: the brain's photos and keyframes, the
  tracker) and `image_bbx/compressed` (as before; the page's JPEG fallback). No frame
  passes through Python; a frame's pictures carry its detections' stamp (as before, the
  time the pipeline was done with it). CPU (2026-12-23, awake, sensors idle, a page on the
  map and Fast with boxes): the Hailo process 42 % of a core with Fast (before: ~45 % for
  its JPEG alone, plus ~19-21 % for rainbow_web's ffmpeg), 68 % with Sharp too (its 720p
  conversion and encode, +26 %); rainbow_web 27 %, 32 % forwarding Sharp too. rainbow_web forwards the H.264 as it is (its ffmpeg
  only while the Hailo publishes no video). Seen on the robot: both qualities at 15 fps,
  keyframes every second, constrained baseline; the blur and live boxes on the Hailo's
  test video (domain 77). Pitfalls found: `videorate max-rate` let 4-5 stills a second
  through in this pipeline (the valve now opens for one frame at a time); boxes switched on
  before the video's first subscriber did not show (the selector is now checked every
  0.5 s); test nodes rename themselves "Hailo Detection App" (stop them by PID). Still to
  see with the owner: the page on the phone (Fast, Sharp, Boxes), a real face blurred and
  the owner's not (needs the owner enrolled; the gallery is Phase 1), keyframes still
  being taken. hailo_tappas_ros2's `test_add_item_to_existing_gallery` is flaky (random
  embeddings sometimes "similar"): it failed one image build; rebuild.
- Mapping on demand (the owner, 2026-12-10): the phone page's Map tab replaces the
  Places tab (places at its bottom; the Status tab stays, the owner's wish): New map /
  Continue, Auto map, Save (name; the continued map's name updates it), Discard, the
  saved maps with pictures (`/mapthumb/<name>.png`, a style version in the address),
  use / rename / delete. The map view is the unexplored grey to the screen's edges,
  explored light, walls near black (the owner). Seen on the robot that night: new maps
  started, saved (image + pose graph), used, discarded and deleted; auto map driving
  with the owner (fixed through the night: see Localization above) and saving
  `new_map`, now the map in use (`home_live` kept; its places are not on `new_map`).
  Still to see: continuing a map (Continue, then Update), auto map end to end with the
  latest fixes (first move, edge pieces, costmap, planner check), the time from Use to
  "sure" (~35 s before the fixes, the first look should now come at ~15-20 s), and
  `new_map` relocalizing reliably (patchy: ambiguous first looks).
- Relocalization (`docs/brain.md` "Relocalization"; built 2026-12-10): the brain finds
  the pose that fits one lidar scan anywhere on the map (`rainbow_brain/relocalize.py`)
  and sends it to AMCL; at rest when AMCL is not sure for 10 s (no motion), and with a
  confirming 30 deg turn there and back only when a person asks ("look around", the
  phone page's Relocalize button, `/brain/relocalize`): trips while lost stay refused
  (it may stand on a desk or a bed). Unit-tested on 10 recorded scans; the same method
  by hand found the robot at 5 hidden spots (AMCL sure after the turn each time) and
  rightly gave no answer in the living room. On the robot (2026-12-10): a pick-up and
  put-down detected, AMCL reset, then the at-rest search got an empty scan (spinning
  up; fixed: >= 100 returns); "look around" and the button found the pose but Nav2's
  spin refused the confirming turn ("Collision Ahead", the passage) and the search took
  15-17 s (fixed: 3-5 s; the other turn direction, then 15 deg, are tried). After the
  fixes "look around" found it (6 s), turned 30 deg there and back, AMCL sure; a stop 3 s
  in had not stopped it (fixed). Put on the desk, the brain still said "sure" at the
  floor spot (AMCL's global reset publishes no pose, the old one stayed): trips were
  allowed (fixed: lost after a put-down until AMCL publishes again, marker
  `/data/rainbow/amcl_stale`). On the desk again: lost, no motion, and the search at
  rest found nothing (0.58 on walls); since then no search at rest after a pick-up until
  sure again (`/data/rainbow/carried`). A look around from the floor took 3 looks (one
  ambiguous, one AMCL at 0.42 m) before sure; since then one more confirming turn
  before a new look, and the steps show in a banner on the phone page
  (`/relocalize/status`). The next look around: AMCL sure on the third look, then my
  check of the scan at its pose failed by a hair (0.70 < 0.7) and global localization
  threw the right pose away (fixed: up to 3 settling turns, no new pose where AMCL
  agrees, a looser check once AMCL is sure, global localization only when nothing fit).
  The pick-up lines were spoken while quiet (the answer window); never now. Still to
  see: those, that the lidar is not woken too often at rest, and the stop. Next: pick-up detection while the motors
  are off (then automatic relocalization never turns after a pick-up), later "not
  floor" zones on the map (desk, bed, sofa). Then the photo fallback
  (v2) for furnished rooms like the living room. A 30 deg Nav2 turn moved AMCL's
  heading by 41-46 deg each time (spin overshoot or gyro scale?): check.
  Photos on the move (since 2026-12-09, `rainbow_brain/keyframes.py`): kept while AMCL
  is clearly sure, with the camera's pose, in `/data/rainbow/keyframes/<map>/` (one per
  0.5 m cell and 45 deg direction, two lightings, no expiry); seen working, poses
  checked by the owner (58 photos on 2026-12-10, the living room only since then).
- ROS 2 Lyrical (branch `lyrical`, 2026-12-11, merged into `main` 2026-12-12; image tag `robot_pi_4wd_ros-robot:latest`,
  the Jazzy image kept as `:jazzy`: `docker tag robot_pi_4wd_ros-robot:jazzy
  robot_pi_4wd_ros-robot:latest && docker compose up -d --no-build` goes back). Ubuntu
  26.04, Python 3.14, Nav2 1.5.3. What changed for us: robot_localization 3.11's EKF is a
  lifecycle node (LifecycleNode, autostart) and publishes under `base_link_frame_output`
  (default base_link: two parents for base_link, TF split; set base_footprint);
  `enable_stamped_cmd_vel: false` on every Nav2 velocity server (Lyrical defaults to
  TwistStamped; our chain and the ESP take Twist); `error_code_name_prefixes`;
  `action_server_result_timeout` and the graceful controller's `transform_tolerance` /
  `max_robot_pose_search_dist` gone (the 1.0 s tolerance for AMCL's lag has no
  replacement: watch for TF_ERROR aborts); trees: `ValidatePath` (was IsPathValid),
  `RoundRobin wrap_around="true"` (Lyrical stops after the last child); websockets 15
  (Jazzy 10.4): the page and the agent link use `websockets.legacy.server.serve`;
  libcamera v0.3.1 needs `-include cstdint` and werror off; ArducamDepthCamera 0.1.24
  (`--no-deps`, works with numpy 2); lgpio from Ubuntu (0.2.0). The ESP firmware (built
  for Jazzy) works with Lyrical's agent. Cold start seen clean (Nav2 active in ~30 s),
  once with AMCL's bond timing out during the start-up load and recovering by itself.
  Still to see with the owner: a drive and Nav2 trips, the eyes, the ToF while moving,
  sleep and wake. Fixed 2026-12-12: the localization manager's bond reset AMCL now and
  then (pose lost; `bond_timeout` 0), every goal failed "Failed to transform end pose to
  global frame" (AMCL's `transform_tolerance` 1.0 s now does what the controller's did),
  and STVL 2.7.0 never activated its `voxel_grid` publisher (the page's voxels empty):
  a patched build in `/colcon_ws` over apt's (`patches/stvl-activate-voxel-publisher.patch`;
  the running container got it by the same build by hand).
- STVL patch (`patches/stvl-activate-voxel-publisher.patch`, 2026-12-12): STVL 2.7.0 never
  activates its `voxel_grid` publisher on Lyrical (its `lyrical` branch too; no upstream
  issue yet). Later (the owner): report it upstream (issue + PR, posted by the owner);
  once a fixed release is in apt, drop the patch, the Dockerfile's STVL build (and
  `STVL_COMMIT`) and `/colcon_ws/src/spatio_temporal_voxel_layer` in the container.
- Night of 2026-12-12/13 (auto map and the robot, fixes deployed): still to see with
  the owner: Continue on `new_map` and auto map with SLAM's new settings (stricter loop
  closure: no fold seen in one run; `transform_timeout` 1.0 s for the "Failed to
  transform end pose" aborts, 6 in one run), the first move from a cramped start (most
  open direction, `open_headings`), long trips now logging why the near edges were left
  ("near edges left"). The wake word at 0.4 (was 0.2, set for a child's voice; 0.3 still woke on background speech): check a
  child still wakes it. The mic hears ~0.6 s low-frequency bursts every few seconds in a
  silent room (source unknown: listen with the page's 🔊). The Hailo driver logs kernel
  warnings (`find_vma` from `hailo_vdma_buffer_map`, 121 in 3 h, kernel 6.18). The Pi's
  load average was ~14 while mapping with the page's camera on.
- rainbow_web's CPU with a page on the map (2026-12-13): ~18 % of a core with the robot
  asleep and no camera (one Python thread at ~15 %), against ~7 % measured on 2026-11-28
  (Jazzy); the page keeps the phone awake by default, so it costs that all the time.
  It decodes `/tf` (~34/s) and `/odom` (~30/s) on the main node (~22 subscriptions,
  timers, services) with one SingleThreadedExecutor. To do: `/tf` and `/odom` on a small
  node with its own executor thread (as the brain's `brain_inputs`), and fewer updates
  to the page while asleep (nothing moves). Measure first (py-spy is not in the image).
- The robot's own Wi-Fi (2026-12-19): `pi-files/rainbow-hotspot.sh` (host service) opens the
  NetworkManager profile `rainbow-hotspot` (SSID "Rainbow", 10.42.0.1) 60 s after boot with no
  network, or 4 min after losing the one it was on (forgetting it from the page: at once); every
  5 min, only with nobody on it, it drops the hotspot ~10 s to look for a saved network (a phone
  can miss it then). The System tab's Wi-Fi (`rainbow_web/wifi.py`, the host's nmcli through
  `nsenter -t 1`) scans, joins with a password, forgets. Installed on the Pi; seen 2026-12-21:
  the fallback after forgetting home, a phone on Rainbow, joining home from the page, back on
  192.168.1.172. Still to see: a wrong password (back on Rainbow), boot away from home, and
  `iw ... scan ap-force` on the Pi's brcmfmac (else the page lists the last scan the fallback
  saved). The Pi's clock is wrong until it reaches the internet (journal times off).
- Calibrate the Camera Module 3 (the files in `calibration/` are for the IMX296).
- Whisper on the Hailo (speech to text without the Mac): later, after the brain.
- Hailo container (2026-12-11, Trixie): image `hailo_tappas_ros2:trixie-dev`, built on
  the Pi (`~/hailo-trixie`, a copy of hailo_tappas_ros2's `main`, b1421d7: the `trixie`
  branch, fast-forwarded into `main` on 2026-12-18; the Pi's `~/hailo_tappas_ros2` holds
  the compose files, its git repaired that day): debian:trixie, ROS 2 **Lyrical** from Ar-Ray-code's .deb for
  Raspberry Pi OS Trixie (SHA-256 pinned; no official ROS binaries exist for Debian),
  RMW pinned to Fast DDS; HailoRT 4.23.0 / TAPPAS core 5.1.0 from Raspberry Pi's Trixie
  repo, pinned to the host's (its key from the `raspberrypi-archive-keyring` .deb: the
  old `raspberrypi.gpg.key` is SHA-1 bound and Trixie's apt rejects it;
  `python3-hailo-tappas` needs its epoch, `=0:5.1.0`). HailoRT 4.23 rejects the old
  TAPPAS 3.31 face models ("HEF is outdated"): yolov8m, scrfd_10g and
  arcface_mobilefacenet from Model Zoo v2.17.0. TAPPAS 5.1's `libscrfd_post.so` looks
  for the old model's layer names (conv47...) and crashed (SIGSEGV in get_xtensor) on
  the Model Zoo's (conv41...): the image builds TAPPAS master's scrfd.cpp (that rename
  only; commit and SHA-256 pinned) into `/usr/local/lib/hailo_tappas_ros2/`. The
  hailo-apps-infra fork (tag unchanged) gets `patches/hailo-apps-infra-tappas5.patch`
  (`vstream_info()` became `quant_info()`/`format()`/`nms_shape()`), installed
  `--no-deps` (its numpy<2 has no Python 3.13 build; numpy 2 and OpenCV from Debian).
  colcon test needs `--python-testing pytest` (Trixie's setuptools ignores
  `tests_require`). Jazzy (the robot then) and Lyrical (Hailo) talked: the message hashes of
  Image, CompressedImage and Detection2DArray are identical; detections reach the brain
  and tracker at 15 Hz, `image_bbx/compressed` ~13 fps (the raw `image_bbx` is created
  but never published, as before). Do not mix the two distros' `ros2` CLIs: they share
  the host's ros2 daemon and fail (xmlrpc "unknown tag"); use `--no-daemon`.
  `power_manager` stops and starts face_recognition in it over the socket (seen
  2026-12-11). Still to see: whether saved faces are still recognised (new ArcFace
  model; else learn them again) and the camera not mirrored (`hflip` in
  `hailo_params.yaml`). `~/hailo_tappas_ros2/docker-compose.yaml.bookworm` has the old
  image's compose file. Its boxes
  are normalized (0-1) and stamped on publishing. Its camera outputs since 2026-12-23
  (H.264, stills, the privacy blur): see "Phase H" in the open work.
- Host runs hot: ~75 C with the Pi only ~16% busy (2026-11-26, robot
  stripped), and it has hit the soft temperature limit, capped clocks and
  under-voltage since boot (`vcgencmd get_throttled` 0xf0000). The 3 GHz
  overclock (`arm_freq=3000`) was dropped on 2026-11-28 (commented out in
  `/boot/firmware/config.txt`, backup `config.txt.bak-2026-11-28`); stock
  2.4 GHz since. The kernel shows no fan (no `cooling_fan` hwmon): check the
  fan with the owner, and the temperature and throttling under load at 2.4 GHz.
- Host upgrade (the owner's plan, 2026-12-11), in stages: (1) Raspberry Pi OS Trixie +
  Hailo 4.23 + the Hailo container (done, see above; the robot image builds unchanged
  on Trixie), (2) the robot image's pins on Jazzy, (3) ROS Lyrical in the robot
  container (done 2026-12-11, see ROS 2 Lyrical above), (4) ESP-IDF and
  micro-ROS. Trixie Lite runs from the 238 GB SD card in the
  slot (copied there from a 64 GB USB card with `rpi-clone` (geerlingguy fork, pinned)
  on 2026-12-11; the Bookworm system it held is gone, its data on the owner's Mac).
  `BOOT_ORDER` 0xf461: the slot card first, then USB. The 64 GB card's USB adapter
  (usb-storage at 480M) returns wrong 4 KB blocks now and then (the same file read
  three times gave different checksums): it corrupted ~20 files in the copy
  (localization's container segfaulted at every start on a damaged `bond` library).
  Repaired from trusted sources only (`apt-get install --reinstall` for what `dpkg -V`
  flagged, Docker images deleted and rebuilt, volumes and home checked against the
  Mac backup: clean). Never use that adapter or its card as a fallback. Trixie's 16K-page kernel (`kernel_2712`, 6.18) made
  NetworkManager, `ip` and others segfault on this Pi: `kernel=kernel8.img` (4K
  pages) under `[pi5]` in config.txt (cause unknown; the Pi's bootloader is
  2026-09-25, maybe try an update). config.txt otherwise as before (I2C, PCIe gen 3,
  the two camera overlays). Hailo: `hailo-all` 5.1.1 (HailoRT 4.23.0, driver via
  dkms for the 4K kernel). Carried over: the udev rule (`ttyUSB_ROS`),
  `rainbow-mdns`, `i2c-dev`, the home folder and both Docker volumes (Bookworm's
  backup on the owner's Mac). Not yet: the ALFA Wi-Fi driver (rtl8812au; the owner
  does not need it now). Sensor rates at rest as before (IMU 49 Hz, odom_raw 20 Hz,
  EKF 28 Hz); the EKF missed its rate during image builds and wake-ups.
