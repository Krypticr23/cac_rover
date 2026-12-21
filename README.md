# cac_rover

The code that runs **on the rover**: cac_bot driven by a **Jetson Orin Nano** (JetPack 7.2+, Ubuntu
24.04, **ROS 2 Jazzy**, the same ROS as the sim; JetPack 6 / Ubuntu 22.04 / Humble still works). It covers the drive link to the team's ESP32, the RPLidar and
RealSense drivers, RTAB-Map, Nav2, and the full-autonomy stack (marker localizer, crater
detector, keep-out band, mission).

It is exported from the simulation repo `cac_sim` (Jazzy + Gazebo), where all of this is
developed and tested. Nothing here needs Gazebo. `tools/sync_from_cac_sim.sh` refreshes this
repo from a `~/cac_sim` checkout.

**Testing on the robot: [TESTING.md](TESTING.md)**, stage by stage, from a laptop with no
hardware to the full mission with the arm.

## Setup on the Jetson (once)

**Flash JetPack 7.2 or later** (Jetson Linux R39, Ubuntu 24.04). The Orin Nano dev kit has no SD
card image for JetPack 7: install from NVIDIA's USB ISO or SDK Manager. The board's UEFI/QSPI
firmware must already be the JetPack 6 generation; a kit on older factory firmware needs the
JetPack 6 update first (NVIDIA's Orin Nano dev kit guide). `cat /etc/nv_tegra_release` shows what
is installed (R39 = JetPack 7, R36 = JetPack 6).

`jetson_setup.sh` picks the ROS distro from the Ubuntu release (24.04 -> Jazzy, 22.04 -> Humble)
and installs ROS 2 itself if `/opt/ros/<distro>` is missing. `rover_autostart.sh` sources
whichever is installed.

```bash
git clone <this repo> ~/cac_rover
bash ~/cac_rover/scripts/jetson_setup.sh          # ROS packages, udev, build, power mode 15W
bash ~/cac_rover/scripts/jetson_setup.sh --yolo   # also the YOLO venv (then follow what it prints)
source ~/cac_ws/install/setup.bash                # add to ~/.bashrc
```

- **Power mode.** `jetson_setup.sh` picks the nvpmodel mode by **name** (`POWER_MODE=15W` by
  default; `POWER_MODE=MAXN_SUPER` for full speed). It leaves the clocks to DVFS. `--max-perf`
  also runs `jetson_clocks`, which pins every clock at its maximum, so use it for benchmarking only.
- **Ports.** The udev rules create `/dev/rplidar` (CP2102) and `/dev/rover_mcu` (CH340/CH9102).
  If the ESP32 is also a CP2102, pass `mcu_port:=/dev/serial/by-id/...` instead.
- **Drive firmware.** `firmware/motor_esp32_v2/motor_esp32_v2.ino` is the team's drive ESP32
  sketch (v2 board, with encoders), kept here unchanged; `rover_bridge.py` (`mcu_protocol:=drive`)
  is its host side. Flash it with arduino-esp32 core 3.x, board "ESP32 Dev Module".
- **OpenCV.** If the system OpenCV has `cv2.aruco` (JetPack 6 ships 4.8) it is kept. Otherwise
  the setup installs Ubuntu's `python3-opencv` (24.04: 4.6, which has aruco).
- **YOLO / torch.** The CUDA torch wheels are per JetPack: 7.2 is CUDA 13 + Python 3.12, so
  JetPack 6 wheels will not load. Rebuild the TensorRT engine on the board after reflashing.

## Run

```bash
# 1. bring-up: sensors, ESP32 bridge, RTAB-Map, Nav2, localizer, craters. Drive with teleop.
ros2 launch cac_rover rover_autonomy.launch.py camera_height:=0.60 camera_pitch_deg:=15 lidar_height:=0.70
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 topic echo /localization/status       # "initialized": true once the start-zone tags agree

# 2. the mission, wheels only (the ESP32 link has no arm): anchor, find the pile, Nav2 legs
ros2 launch cac_rover rover_autonomy.launch.py camera_height:=... mission:=true
ros2 launch cac_rover rover_autonomy.launch.py camera_height:=... mission:=true pile:=7.6,2.5   # no pile built

# STOP the wheels (held until false)
ros2 topic pub --once /estop std_msgs/msg/Bool '{data: true}'

# lower-level launches
ros2 launch cac_rover rover_real.launch.py                         # lidar + bridge + slam_toolbox
ros2 launch cac_rover rover_real.launch.py mapping:=rtabmap lidar_tilt_deg:=0 odom_source:=icp nav:=true
ros2 launch cac_rover bridge_test.launch.py                        # bridge vs a fake board, no hardware
ros2 launch cac_rover sensor_mapping.launch.py                     # lidar + camera mapping bench
```

Run RViz on a laptop with the same `ROS_DOMAIN_ID`, not on the Jetson
(`config/rover_nav.rviz`).

### The 4-servo arm (`arm:=servo`)

The rebuilt robot (BOT_URDF): four 270 deg PWM servos (`arm_yaw`, `arm_shoulder`, `arm_elbow`,
`arm_wrist`) driven by the package in `bot_arm/` (its README: wiring, zeroing, trims, poses).
`jetson_setup.sh` links `bot_arm/` into `~/cac_ws/src` and builds it with `cac_rover`.

```bash
# the arm alone, on the bench (slider panel, RViz): zero and trim it first
ros2 launch bot_arm arm.launch.py backend:=serial port:=/dev/ttyUSB1
# bring-up with the arm: servo URDF, Nav2's servo footprint, the arm driver (servos limp until commanded)
ros2 launch cac_rover rover_autonomy.launch.py camera_height:=... arm:=servo arm_backend:=serial arm_port:=/dev/ttyUSB1
# the digging mission: find the pile, dig (3 curls a stop), carry, unload
ros2 launch cac_rover rover_autonomy.launch.py camera_height:=... arm:=servo arm_backend:=serial \
    arm_port:=/dev/ttyUSB1 mission:=true
```

`arm:=false` (the default) keeps the wheels-only mission. Not on the robot yet: the hopper
**gate** has no servo, so the mission's gate commands reach nothing; the poses come from the
CAD and the sim, not from the real arm. Try every pose with `bot_arm`'s `arm_cli.py` before a
mission. This was tested in Gazebo (`cac_sim autonomy.launch.py arm:=servo`) and the launch
was bench-checked without hardware; it has not run on the robot.

Arm arguments of `rover_autonomy.launch.py`: `arm_backend` (none / serial / pca9685; empty =
`bot_arm/config/servos.yaml`), `arm_port` (the servo ESP32; it has no udev name yet, so check
which `/dev/ttyUSB*` it gets), `arm_start_pose` (empty = limp until the first command),
`arm_gui`, `scoops` (per cycle, default 2), `curls` (dig-curl-dump repeats per stop, default 3).

### Autonomy changes in this branch (from the cac_sim servo test suites)

These apply with or without the arm:

- **RTAB-Map `odom_linear_variance` 1e-4** (was 1e-3, `launch/rtabmap.launch.py`): false loop
  closures (map jumps of 0.97 m and 3.07 m in the sim) are now rejected. Real wheels slip more
  than the sim's, so watch `/rtabmap/info` for real loop closures being refused too.
- **Grid noise filter** (`Grid/NoiseFilteringRadius` 0.1 m, `MinNeighbors` 8): drops the scattered
  false obstacles the depth camera makes 3.4-4 m out, which had closed a slalom corridor.
- **Mission** (`scripts/autonomous_mission.py`): the carry plans over mapped ground first; the berm
  approach tries other spots (west, east, up to 0.4 m off the lane) when a mapped obstacle
  touches it; pile look-outs get two tries; mapping and the crater detector pause for each
  dig (`/crater/pause`, `scripts/crater_detector.py`).
- **Nav2**, servo robot only: RPP's collision look-ahead 1.0 s (`launch/nav.launch.py`).

### Start on boot

A systemd service, `cac_rover`, starts the stack whenever the Jetson powers on. Install it once:

```bash
bash ~/cac_rover/scripts/rover_autostart.sh --install   # asks for sudo; enables the service
sudo systemctl start cac_rover                          # start now (or reboot)
```

Its settings are in `~/.config/cac_rover/autostart.env`. Edit that file, then run
`sudo systemctl restart cac_rover` (no reinstall needed):

```bash
ROS_DOMAIN_ID=0
LAUNCH_FILE=rover_autonomy.launch.py
LAUNCH_ARGS="camera_height:=0.60 camera_pitch_deg:=15 lidar_height:=0.70"   # your measured values
DEVICE_WAIT=60      # s to wait for /dev/rplidar and /dev/rover_mcu
```

By default it starts the **bring-up only; the wheels do not move**. Add `mission:=true` to
`LAUNCH_ARGS` only if the rover should drive off by itself about 30 s after power-on
(`mission_delay`). Keep the e-stop in reach when you do.

```bash
systemctl status cac_rover                  # running?
journalctl -u cac_rover -f                  # live log (journalctl -u cac_rover -b: this boot)
sudo systemctl stop cac_rover               # stop it, e.g. before running a launch by hand
sudo systemctl disable cac_rover            # stop starting on boot (enable: turn it back on)
bash ~/cac_rover/scripts/rover_autostart.sh --uninstall   # remove the service
```

The service restarts the stack 5 s after a crash. Only one copy can own the serial ports, so
stop the service before you run `ros2 launch` yourself.

### Arguments that must match the robot

| argument | default | what |
|---|---|---|
| `camera_height`, `camera_pitch_deg`, `lidar_height` | sim mast (0.60 m, 15 deg, 0.70 m) | **measure them.** The localizer rejects tag fixes when the camera height is more than 0.12 m off. |
| `swap_sides`, `invert_left`, `invert_right` | true, false, false | wheel wiring; check with the wheels off the ground |
| `lidar_yaw_deg` | 0 | 180 if forward driving shows as backward `/odom_icp` |
| `lidar_tilt_deg` | 0 | the real lidar is level |
| `pwm_limit` | 80 | max pwm of 255 sent to the ESP32 |
| `max_wheel_speed` | 0.419 | wheel m/s at pwm 255: 50 rpm x 0.160 m wheel, computed, not measured |
| `odom_source` | icp | lidar odometry. The v1 drive sketch has no encoders; with the v2 board, `wheel` (EKF of encoders + gyro) becomes an option, untested |
| `encoders`, `ticks_per_rev` | true, 1440 | the v2 drive board's `ENC` lines drive `/odom` while they arrive (dead reckoning from the commands without them, as with v1). `ticks_per_rev` = counts per WHEEL turn, x4: `calibrate.py drive` measures it |
| `database_path` | `~/.ros/real_rover.db` | **RTAB-Map deletes it at every start** |
| `power_log` | auto | energy log via `tegrastats`, saved to `~/cac_runs/power_*.csv` with Wh |

### On the day: the berm and the arena

CAC gives the berm zone's centre **relative to the starting zone's top-left
corner**, the way the rulebook diagram does: X metres to the right, Y metres
**down**. Pass the numbers exactly as given. Also pass the arena size if you
measure it (the rulebook says "approximately 9 m x 5 m"):

```bash
ros2 launch cac_rover rover_autonomy.launch.py ... berm:=1.0,4.25 arena:=9,5
python3 scripts/arena_layout.py                                  # defaults
CAC_BERM=1.1,4.1 CAC_ARENA=8.9,5.0 python3 scripts/arena_layout.py   # check the numbers first
```

Everything else comes from the printed zone sizes:
- start zone: 2 x 2 m in the top-left corner;
- construction zone: 2 x 1.5 m in the bottom-left corner;
- excavation zone: the last 1.5 m at the far end;
- pile look-outs: 0.6 m before the excavation zone;
- berm approach: 0.7 m east of the drop point.

The launch prints the resulting layout. It refuses a berm outside the arena.
It warns when the berm is not in the bottom-left corner, which usually means
X and Y were swapped or Y was measured up instead of down. The start-zone tags
are placed from the same corner: tag 0 on the west wall, 1.00 m down from it;
tag 1 1.00 m right and 1.95 m down.

## What was optimised for the Jetson

- RTAB-Map `profile:=jetson`: map nodes at 1 Hz, fewer features (same accuracy on the sim's
  run 14 replay, about 40% less CPU).
- RealSense at 640x480 @ 15 Hz, with the driver's point cloud off. The colour clouds for the
  crater detector and pile finder are made once, in C++, inside the Nav2 container. The pile
  finder's cloud is only produced while the mission is looking.
- Fast DDS shared-memory profile for whole camera frames (`config/fastdds_large_images.xml`).
- marker_localizer looks at no more than 5 frames/s, and the crater detector at no more than 5 Hz.
- YOLO: the annotated image and markers are only drawn and sent while someone subscribes. Depth is
  converted per box, not per frame. The CSV is written every 2 s, not every frame. Default 8 frames/s.
- The mission runs on a single-threaded executor (measured at about 1/5 the CPU of the
  multi-threaded one). In drive-only mode it also drops the 20 Hz arm and gate re-send.
- nvpmodel at 15W with DVFS, instead of locked max clocks.

## Status

Bench-tested on Humble in a container, and the launch files on Jazzy (Ubuntu 24.04, x86 laptop),
against `fake_rover_base.py --protocol drive`, which plays the
team ESP32 sketch, with no sensors. `arm:=servo` was bench-launched on Jazzy with
`arm_backend:=none` (2026-12-21). **Nothing has run on the Jetson, the real sensors or the real
arm yet.**
See cac_sim's README, "Real rover: the autonomy stack", for the details and the checks to do
before the wheels go on the ground.
