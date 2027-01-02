# cac_rover

The code that runs **on the rover**: cac_bot driven by a **Jetson Orin Nano** (JetPack 7.2+, Ubuntu
24.04, **ROS 2 Jazzy**, the same ROS as the sim; JetPack 6 / Ubuntu 22.04 / Humble still works). It covers the drive link to the team's ESP32, the
RealSense driver (and the RPLidar's, now only a wall-masked backup: see "The wall rule and the lidar switch"), RTAB-Map, Nav2, and the full-autonomy stack (marker localizer, crater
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

### The easy way: `run_rover.sh`

```bash
nano ~/cac_rover/run_rover.sh        # change the settings at the top, save
~/cac_rover/run_rover.sh --check     # shows the dump site and the command; starts nothing
~/cac_rover/run_rover.sh             # starts the rover
```

After every `git pull`, build first:
`cd ~/cac_ws && colcon build --symlink-install --packages-select cac_rover bot_arm`

| Setting | Meaning |
|---|---|
| `DUMP_RIGHT`, `DUMP_FORWARD` | where the rover drops its load, metres from the **starting corner** (the arena corner inside the start zone), looking down the arena: right, then forward |
| `MISSION` | `true` = drives by itself (it asks for Enter first); `false` = sensors and maps only |
| `TIME_LIMIT`, `CYCLES` | 600 s prelims / 900 s final; most trips to make (1 for a first test) |
| `CAMERA_HEIGHT`, `CAMERA_PITCH` | the front camera's mount; measure again if it moved |
| `LIDAR`, `REAR_CAMERA` | `off` / `assist` / `full`; the rear webcam's `/dev/v4l/by-id/...` |
| `ARM`, `ARM_PORT` | `true` = dig with the arm, on that USB board; `false` = wheels only |
| `EXTRA` | any other launch argument |

```
 far end (dig pile)
 |                         |
 |              X dump     |   DUMP_FORWARD: metres ahead   (0..9)
 |                         |   DUMP_RIGHT:   metres right   (0..5)
 O-------------------------+
 starting corner (0, 0)
```

The rover may be placed facing any way: it turns until it sees the AprilTags on the start
zone's walls and works out its place from them. The tags must be exactly at their spots
(tag 0 on the end wall, tag 1 on the side wall, each 1.00 m from the starting corner), and the
rover needs about 0.7 m clear of both walls to turn.

The same by hand:

```bash
# 1. bring-up: sensors, ESP32 bridge, RTAB-Map, Nav2, localizer, craters. Drive with teleop.
ros2 launch cac_rover rover_autonomy.launch.py camera_height:=0.61 camera_pitch_deg:=14
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 topic echo /localization/status       # "initialized": true once the start-zone tags agree

# 2. the mission, wheels only (the ESP32 link has no arm): anchor, find the pile, Nav2 legs
ros2 launch cac_rover rover_autonomy.launch.py camera_height:=... mission:=true
ros2 launch cac_rover rover_autonomy.launch.py camera_height:=... mission:=true pile:=7.6,2.5   # no pile built

# STOP the wheels (held until false)
ros2 topic pub --once /estop std_msgs/msg/Bool '{data: true}'

# lower-level launches
ros2 launch cac_rover rover_real.launch.py                         # lidar (full) + bridge + slam_toolbox
ros2 launch cac_rover rover_real.launch.py mapping:=rtabmap lidar:=off nav:=true      # camera only
ros2 launch cac_rover rover_real.launch.py mapping:=rtabmap lidar_tilt_deg:=0 odom_source:=icp nav:=true   # old lidar setup
python3 scripts/bridge_check.py                                    # is the bridge OK? simulated board, PASS / FAIL
ros2 launch cac_rover bridge_test.launch.py                        # bridge vs a fake board, no hardware
ros2 launch cac_rover sensor_mapping.launch.py                     # lidar + camera mapping bench
```

Run RViz on a laptop with the same `ROS_DOMAIN_ID`, not on the Jetson
(`config/rover_nav.rviz`).

### The 4-servo arm (`arm:=servo`)

The rebuilt robot (BOT_URDF): four 270 deg PWM servos (`arm_yaw`, `arm_shoulder`, `arm_elbow`,
`arm_wrist`) driven by the package in `bot_arm/` (its README: wiring, zeroing, trims, poses).
`jetson_setup.sh` links `bot_arm/` into `~/cac_ws/src` and builds it with `cac_rover`.

The arm's ESP32 runs the team's sketch `caterpillar_arm/Rover_Esp32/ESP32_2_Servos_Only`
(yaw GPIO26, shoulder 25, elbow 14, scoop 13, gate 27). `bot_arm`'s `esp32_arm` backend, the
default, speaks its protocol. `caterpillar_arm/` also holds the team's arm window, browser page
and recorded motions.

```bash
# 1. no hardware: the arm driver against a simulated board (about 40 s, must end ARM BRIDGE OK)
python3 ~/cac_rover/scripts/arm_bridge_check.py
# 2. find the arm board (the drive board is a different one)
ls /dev/serial/by-id
# 3. the arm alone, slider panel and RViz. Hold the arm straight out in front first
ros2 launch bot_arm arm.launch.py backend:=esp32_arm port:=/dev/serial/by-id/...
# 4. the digging mission: ARM=true and ARM_PORT in run_rover.sh, or by hand:
ros2 launch cac_rover rover_autonomy.launch.py arm:=servo arm_port:=/dev/serial/by-id/... mission:=true
# the team's own window instead (not at the same time: one program per USB port)
python3 ~/cac_rover/caterpillar_arm/Arm_GUI/arm_gui.py          # --demo = no arm
```

**Before the first mission with the arm:**
- **It jumps.** On the first move after power-up the board snaps the arm straight out in front
  and the gate to 90 deg. Hold the arm there and keep hands clear.
- **Check the directions** one joint at a time at low speed (step 3). They come from the team's
  drawing settings; the yaw direction is the least certain. Fix a wrong one in
  `bot_arm/config/profile_esp32_arm.yaml` (bot_arm README, "The real arm board").
- **Set the gate angles** there too (`gate: closed_deg, open_deg`). Until both are set the gate
  does not move and the hopper cannot unload.
- **No overload protection** in this sketch: cut the servo supply if a servo jams.

The mission uses poses inside the arm's measured limits. If the board goes silent or restarts,
the arm driver stops sending and the mission stops the rover. Not run on the real arm yet.

`arm:=false` (the default) is the wheels-only mission. Other arguments: `arm_backend`
(`esp32_arm`, or `none` / `serial` / `pca9685`), `arm_start_pose` (empty = no move until the
first command), `arm_gui`, `scoops` (per cycle, default 2), `curls` (per stop, default 3).

### Autonomy changes in this branch (from the cac_sim servo test suites)

These apply with or without the arm:

- **RTAB-Map `odom_linear_variance` 1e-4** (was 1e-3, `launch/rtabmap.launch.py`): false loop
  closures (map jumps of 0.97 m and 3.07 m in the sim) are now rejected. Real wheels slip more
  than the sim's, so watch `/rtabmap/info` for real loop closures being refused too.
- **Grid noise filter** (`Grid/NoiseFilteringRadius` 0.1 m, `MinNeighbors` 8): drops the scattered
  false obstacles the depth camera makes 3.4-4 m out, which had closed a slalom corridor.
- **Crater detector** (2027-01-02): frames taken while the rover is tipped are skipped
  (`min_near_frac`) and patches wider than 1 m are not craters (`max_width`). A false 2.8 m
  "crater" had closed the way out of the start zone in the sim.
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
LAUNCH_ARGS="camera_height:=0.61 camera_pitch_deg:=14 lidar_height:=0.70"   # your measured values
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
| `camera_height`, `camera_pitch_deg` | 0.61, 14 | measured 2026-12-23 (gravity and the floor in the depth image). **Measure them again if the mount moves**: a wrong pitch also makes the gyro under-read turns. The localizer rejects tag fixes when the camera height is more than 0.12 m off. (`lidar_height` too, only with `lidar:=full`.) |
| `lidar` | assist | **the lidar switch.** `assist`: the camera does everything, the wall-masked lidar only backs up the slip check (unplugged or stale: ignored). `off`: no RPLidar. `full`: the old lidar setup (needed for `odom_source:=icp`; uses the walls). `true` = full, `false` = off |
| `wall_mask`, `wall_margin` | true, 0.30 | every depth consumer reads `/masked/depth`: nothing on, past or within 0.30 m of a wall |
| `tag_layout` | wall | where the start-zone tags are: see "On the day" |
| `time_limit` | 600 | s of run: **600 in the prelims, 900 in the final**. The mission plans to finish 20 s early |
| `cycles` | 20 | cap on dig-carry-dump cycles; 20 = as many as the time allows. `cycles:=1` for a first test |
| `swap_sides`, `invert_left`, `invert_right` | false, false, false | the drive sketch (`firmware/motor_esp32_v2`, 2026-12-23) fixes the directions itself, so RC and the Jetson agree. Flash that sketch first: with an older one the rover drives BACKWARDS. Check with the wheels off the ground |
| `ignore_encoders` | FL | broken encoders left out of their side's mean; empty once repaired |
| `odom_source` | wheel | `mixed` also fuses visual odometry's forward speed into the EKF |
| `lidar_yaw_deg`, `lidar_tilt_deg` | 0, 0 | lidar fitted only: 180 if forward driving shows as backward `/odom_icp`; the real lidar is level |
| `pwm_limit` | 80 | max pwm of 255 sent to the ESP32 |
| `max_wheel_speed` | 0.445 | wheel m/s at pwm 255, measured on the floor 2026-12-23 |
| `track_scale` | 1.9 | how much the wheels slip in turns, measured on tiles 2026-12-23; **redo on sand** (`calibrate.py spin`). With `pwm_limit` 80 turns top out near 0.34 rad/s |
| `odom_source` | wheel | EKF of the v2 board's encoders + the D435i gyro (heading from the gyro alone). `icp` = lidar odometry, needs `lidar:=full`; `visual` = RTAB-Map's own, lost track on the real floor once (2026-12-01) |
| `encoders`, `ticks_per_rev` | true, 2800 | the v2 drive board's `ENC` lines drive `/odom` while they arrive (dead reckoning from the commands without them, as with v1). `ticks_per_rev` = counts per WHEEL turn, x4: `calibrate.py drive` measures it |
| `database_path` | `~/.ros/real_rover.db` | **RTAB-Map deletes it at every start** |
| `power_log` | auto | energy log via `tegrastats`, saved to `~/cac_runs/power_*.csv` with Wh |

### The dump site: `dump:=RIGHT,FORWARD`

Metres from the **starting corner** (the arena corner inside the start zone) to the centre of the
dump site, looking down the arena: right first, then forward, both positive.

```bash
CAC_DUMP=4.25,1.0 python3 scripts/arena_layout.py                # check it first
ros2 launch cac_rover rover_autonomy.launch.py ... mission:=true dump:=4.25,1.0
```

`4.25,1.0` is the rulebook's spot and the default. It is measured from the corner, not from where
the rover is parked. The rover drives at the site from the far side, facing the start end: leave
about 1.7 m free beyond it and 0.45 m to each side wall. `dump:=` wins over `berm:=` below, which
is the same point with the two numbers the other way round.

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
X and Y were swapped or Y was measured up instead of down.

**Tags: only on the start zone's walls** (organisers, 2026-12-21: markers "strictly
restricted to the wall attached to the Starting Zone", and nothing on a marker's back).
Measured from the same top-left corner, plate top 0.45 m up (`tag_top:=`):

| `tag_layout` | tag 0 | tag 1 |
|---|---|---|
| `wall` (default) | west wall, 1.00 m down, facing east | north wall, 1.00 m right, facing south |
| `west2` | west wall, 0.50 m down | west wall, 1.50 m down |
| `west` | west wall, 1.00 m down | (none) |

The old stand at the zone's south edge (`legacy`) is no longer allowed.
Put the rover near the **middle** of the start zone, about 0.7 m from both walls: it turns in
place to find the tags before it knows where it is.

**Time:** prelims are a 10 min run (`time_limit:=600`, the default), the final a 15 min run
(`time_limit:=900`). `cycles` defaults to 20, i.e. as many as fit: after the first cycle, another
starts only if the mean measured cycle + 25 s still fits before `time_limit` - 20 s (sim,
drive-only: cycles take 75-185 s, so 2-4 in the prelims). Everything stops at the buzzer
except a dump already under way, and so does the mission: at `time_limit` it cancels the Nav2
goal and stops the wheels, unless it is unloading at the berm (then it finishes that first).

## The wall rule and the lidar switch

"Walls cannot be used for mapping, autonomous navigation, or collision avoidance, and teams
shall not use the arena walls for sensing", and the team must prove it at inspection. A
level 360 deg lidar in a 9 x 5 m walled arena sees mostly wall, and ICP odometry locks onto
it, so nothing depends on the lidar any more. What replaced each of its jobs:

| job | with the lidar | now |
|---|---|---|
| odometry | ICP on the scan (walls) | wheel encoders + gyro (EKF); RTAB-Map's visual loop closures correct drift |
| map | depth + scan lines | depth only (as the sim always was) |
| stuck / slip check | scans 2 s apart vs wheels | camera features 2 s apart vs wheels; the lidar, wall-masked, only when the camera has judged nothing for 3 s |

**Proof for the judges:** `scripts/depth_wall_mask.py` sits between the camera and every
depth consumer (RTAB-Map's grid and its visual features, Nav2, the crater detector, the pile
finder, the slip check). Each depth pixel is put in the arena frame (from the start-zone tags)
and dropped if it lies on, past or within 0.30 m of a wall line (the margin covers the tag
anchor's error; 0.15 m let a strip of wall through in the sim); before the first tag fix no
depth is published at all. `ros2 topic echo /wall_mask/status` shows the frames masked. The
arena edge the planner keeps off is drawn from the arena size (`arena_keepout.py`), never
sensed. Sim check (2026-12-21, drive-only, 0.30 m margin, 3 runs): the final RTAB-Map grids
had no occupied cell on, past or within 0.15 m of a wall line in 8 of 10 runs, and 4 and 7
in the other two (the tag anchor's error moves the masked band). The old lidar setup on the
same arenas: 41 and 58 such cells.

**The lidar switch** (`lidar:=`, one argument, rover_autonomy default `assist`):

| `lidar:=` | driver | map | odometry | slip check |
|---|---|---|---|---|
| `off` | not started | depth | wheel + gyro | camera |
| `assist` | runs | depth (scan NOT used) | wheel + gyro | camera first; wall-masked scan as backup |
| `full` | runs | depth + scan | `icp` allowed | raw scan (walls included: not for the competition) |

In `assist` the lidar can't hurt: points within `wall_margin` of a wall are dropped (no scan
at all before the tag fix), it is only asked when the camera has said nothing for 3 s, and an
unplugged or stale lidar (no scan for 1 s) is ignored. `/safety/status` shows it:
`"lidar": "ok" | "stale" | "absent" | "no_anchor" | "off"`, `"slip_source": "camera" | "scan" |
null`, and per-detector counts under `"detectors"`. With the walls masked, the lidar sees only
boulders and rocks: under ~40 points (e.g. nothing nearby) it judges nothing. Bench test
(2026-12-21, faked wheels + scan, no camera): the scan check followed the wheels to 1 cm,
flagged a slip within 4 s, and once the scan was cut it dropped out within 2 s.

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
