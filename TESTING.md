# Testing the rover

How to bring the autonomy up on the real cac_bot, one stage at a time. Each stage tests one
thing, so when something fails you know which part it was. Do not skip ahead: a later stage
assumes every earlier one passed.

**What has been tested so far (2026-12-21):** everything below ran in the Gazebo sim
(`cac_sim`), and the launch files were started on a laptop with no hardware attached. **None
of it has run on the Jetson, the real sensors, the real arm or real sand.** Expect to tune.

## Rules for every test

- **E-stop first.** Know the command before the wheels turn, and keep it in a terminal:
  `ros2 topic pub --once /estop std_msgs/msg/Bool '{data: true}'` (the bridge holds the
  wheels until you send `false`). Pulling the ESP32's USB also stops them (watchdog).
- **Wheels off the ground** until stage 5.
- **Low speed.** `pwm_limit:=80` (of 255) is the default; leave it there until stage 6.
- **Arm on its own supply**, not the ESP32 or Jetson 5 V; grounds joined.
- **The arm's first command jumps at full speed** (hobby servos report nothing back, so the
  driver cannot ramp from an unknown angle). Before starting the arm driver, put the arm in
  `stow` by hand, or support it and keep clear.
- **One change at a time**, and write down the launch arguments of every run
  (`~/cac_runs/real/<date_time>/` keeps the log of each run, see stage 6).
- Run RViz on a laptop with the same `ROS_DOMAIN_ID` (`config/rover_nav.rviz`), not on the Jetson.

## Stage 0: on a laptop, no hardware

Checks the install and the launch files before the robot is involved.

```bash
python3 ~/cac_rover/scripts/bridge_check.py            # the bridge by itself: must end with BRIDGE OK (~40 s)
ros2 launch cac_rover bridge_test.launch.py            # by hand: bridge against a fake ESP32
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # second terminal: wheel commands
ros2 topic echo /rover/status                          # third terminal
# the arm driver alone, no servos (sliders + RViz)
ros2 launch bot_arm arm.launch.py backend:=none
```

**Pass:** `/rover/status` shows DRIVE commands that follow teleop, `/estop` stops them, and
the arm moves in RViz when you drag the sliders.

## Stage 1: the Jetson

```bash
bash ~/cac_rover/scripts/jetson_setup.sh     # once; builds cac_rover and bot_arm
ls -l /dev/rplidar /dev/rover_mcu             # the udev names
ls /dev/ttyUSB*                               # find the servo ESP32: it has NO fixed name yet
```

**Pass:** the build finishes for both packages, and the drive ESP32 (and the lidar, if fitted) show up under
their fixed names. Note which `/dev/ttyUSB*` the servo ESP32 gets; unplug it and plug it
back to be sure. Pass that as `arm_port:=`.

## Stage 2: drive link, wheels up

First run `bridge_check.py` (stage 0) on the Jetson too, with the board unplugged or not: it only
uses the simulated board and moves nothing. Then, with the **wheels off the ground**:

```bash
ros2 launch cac_rover bridge_test.launch.py mcu_port:=/dev/rover_mcu   # the real board: motors turn
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**Pass:**
- forward drives both sides forward, and a left turn (`angular.z` > 0) turns left. If not,
  fix it with `swap_sides`, `invert_left`, `invert_right`;
- `/estop` stops the wheels and holds them;
- the wheels stop within about 0.5 s of the last teleop command;
- `/rover/status` says `ENC live`. `no ENC` means `/odom` is only the commands added up;
- every encoder counts (`python3 scripts/encoder_gui.py`, or `/rover/status`), and the two on
  each side count alike. A wheel that lags its same-side partner badly has a bad encoder: list
  it in `ignore_encoders` (default `FL`, broken 2026-12-22). One that is not listed is still
  dropped by the bridge itself after about 0.75 m of driving if it keeps lagging
  (`enc_auto_drop`, logged as `ENC .. DROPPED` and shown in `/rover/status`).

## Stage 3: the arm on the bench, robot still

Follow `bot_arm/README.md` "Zeroing the real arm" first (horns, trims, directions). Then:

```bash
ros2 launch bot_arm arm.launch.py backend:=serial port:=/dev/ttyUSB1   # your servo ESP32
ros2 run bot_arm arm_cli.py check tuck        # offline: torque, height, contacts; nothing moves
ros2 run bot_arm arm_cli.py pose tuck         # then on the real arm, slowly (30 deg/s)
```

Check every pose the mission uses: `stow`, `tuck`, `carry`, `dig`, `curl`, `raise`, `lift`,
`pour`, in that order (the mission's routes: `stow` → `lift` → `tuck`; `tuck` ↔ `carry`;
`carry` → `dig` → `curl` → `raise` → `carry` → `lift` → `pour` → `lift` → `carry` → `tuck`).

**Pass:**
- no pose touches the chassis, a wheel or the hopper;
- `lift` holds without sagging. By the CAD masses it needs about **84 kg·cm** at the
  shoulder; in the sim, 60 kg·cm servos sagged. If yours sag, that is a hardware limit, not
  something to tune away;
- `tuck` stays inside the chassis width (the planner's footprint assumes it does);
- `/arm/status` shows no `error`.

The dig poses were set in the sim. Fix any pose that is wrong with `arm_cli.py set ...`, then
`arm_cli.py save-pose <name>` (it goes to `config/calibration.yaml`, which the mission also
reads to place its dig stop). Commit that file.

## Stage 4: sensors and the map, driving by hand

Measure the mounts first: camera height and pitch. The lidar is only a backup by default (README "The
wall rule and the lidar switch"); with `lidar:=full` also measure its height.
Put the two start-zone tags **on the start zone's walls** (README "On the day": tag 0 west
wall, tag 1 north wall), and park the rover near the middle of the zone.

Check the tags first, with only the camera running (no motor board, nothing moves):

```bash
ros2 launch realsense2_camera rs_launch.py rgb_camera.color_profile:=640x480x15
python3 scripts/tag_check.py --tape 1.50      # one tag, taped: lens to tag centre, m
```

It must list the tag's ID, in nearly every frame, and it prints the tag size that fits the
tape. The default is the team's 0.188 m BLACK square; for other prints pass `tag_size:=` below
(and `--tag-size` to `calibrate.py mounts`). AprilTag 36h11 is the default; `tag_family:=aruco` for DICT_4X4_50.

```bash
ros2 launch cac_rover rover_autonomy.launch.py camera_height:=... camera_pitch_deg:=...
python3 scripts/preflight.py                  # PASS / WARN / FAIL; exit 1 on any FAIL
python3 scripts/calibrate.py mounts           # parked facing the tags: camera height / pitch
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 topic echo /localization/status          # "initialized": true once the tags agree
ros2 topic echo /crater/status
ros2 topic echo /wall_mask/status             # "anchored": true after the tag fix, frames_out climbing
```

Drive a slow loop through the arena by hand and watch RViz.

**Pass:**
- `preflight.py` has no FAIL;
- the anchor initialises from the start zone, and the arena outline in RViz sits on the real
  arena (check a corner and the berm with a tape);
- boulders show up in `/map` where they are, and there are **no obstacle streaks or scattered
  cells on open ground**, especially 3-4 m ahead of the camera. Note where any are: the map's
  noise filter was tuned on the sim's camera;
- craters show in the costmap; flat sand does not;
- **the walls never show up** in `/map` or the costmaps, even when the camera looks straight at
  one from 1 m; `/wall_mask/status` says `anchored` and `masked_fraction` rises when it does.
  Before the tag fix `/masked/depth` publishes nothing (that is intended);
- `/safety/status` `motion_source` is `auto` (lidar:=assist) or `camera` (lidar:=off); while
  driving straight, `slip_source` is mostly `camera` and `scan_m` (what it saw move) stays
  close to `wheel_m`. If `slip_source` is mostly `scan` or `null`, the floor has too little
  texture for the camera: say so, and send `detectors` (frames / judged / no_fit counts);
- with lidar:=assist, `"lidar": "ok"` after the tag fix (`no_anchor` before it). Unplug the
  lidar while parked: within a second or two it reads `stale` and nothing else changes;
- no "map jump" in `/safety/status` after a full loop. If the map stops closing loops at all
  (no loop closures in `/rtabmap/info` after driving past the same place), say so: the odometry
  variance was tightened to reject false ones and real wheel slip may need it looser.

### The rear webcam (optional, helps the tag fix)

The tags are only on the start-zone wall, so the RealSense loses them on every leg away from
it. A USB webcam looking backwards keeps them in view for the first few metres; the marker
localizer reads it, nothing else does (no depth, not in the map). On-board cameras cost no
points (2027 rulebook: only the arena cameras are scored).

```bash
ls /dev/v4l/by-id/                    # use the webcam's ...-video-index0, NOT /dev/videoN
# calibrate once (a printed checkerboard; 8x6 inner corners of 25 mm squares here):
ros2 run v4l2_camera v4l2_camera_node --ros-args -r __ns:=/rear_cam -p video_device:=/dev/v4l/by-id/...-video-index0
ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
    --ros-args -r image:=/rear_cam/image_raw -r camera:=/rear_cam
#   move the board around until CALIBRATE lights up, press it, then SAVE; unpack
#   /tmp/calibrationdata.tar.gz and copy ost.yaml to ~/rear_cam.yaml
ros2 launch cac_rover rover_autonomy.launch.py ... \
    rear_camera:=/dev/v4l/by-id/...-video-index0 rear_camera_info_url:=file://$HOME/rear_cam.yaml \
    rear_camera_height:=... rear_camera_pitch_deg:=... rear_camera_x:=...
```

Automatic exposure is switched on at every start. Check it with
`ros2 param get /rear_cam/rear_camera auto_exposure` (3 = automatic, 1 = manual; on an older
kernel the name is `exposure_auto`).
If the tags look washed out or smeared while driving, fix the exposure by hand, in this order
(the camera refuses a time while it is on automatic). Units are 0.1 ms, so 100 = 10 ms; lower =
darker and less blur. It lasts until the next start:

```bash
ros2 param list /rear_cam/rear_camera | grep -i expos        # the names this camera really has
ros2 param set /rear_cam/rear_camera auto_exposure 1
ros2 param set /rear_cam/rear_camera exposure_time_absolute 100
```

Measure the lens: height above the floor, pitch down, and its distance D back from the hopper
box's FRONT face: `rear_camera_x` = 0.196 - D (on the back face of the 0.40 m frame: -0.204).
Without a calibration file it assumes `rear_camera_hfov_deg` (70) and warns: ranges are then
only as good as that number.

**Pass:** park with the BACK to the tags 1-2 m away: `/localization/status` shows
`"/rear_cam/image_raw": {"fixes": ...}` climbing, and the anchor agrees (within ~5 cm) with
the one the RealSense gives when you turn the rover round to face them.

## Stage 5: calibrate the drive, wheels on the ground

```bash
python3 scripts/calibrate.py direction --yes        # 0.3 m and back: wheels, turn sign (lidar mount with lidar:=full)
python3 scripts/calibrate.py drive --dist 3 --yes   # max_wheel_speed (--tape to type in a taped distance)
python3 scripts/calibrate.py spin --yes             # track_scale
```

Each prints the launch argument to change. Restart with them before stage 6.

With the v2 drive board, first check `ros2 topic echo /rover/status`: it must say `ENC live`.
The counts shown (FL FR RL RR) are the board's raw ones, and each must count UP on a positive
pwm. The sketch of 2026-12-23 makes a positive pwm drive forward, and `swap_sides` /
`invert_left` / `invert_right` default to false, so all four must count UP when the rover drives
forward. Fix a wheel that goes the other way in the sketch: `INV` if the wheel itself turns
backwards, `ENC_INV` if only its count is reversed. To check by hand before launching (motors unpowered), run
`python3 scripts/encoder_gui.py`, turn one wheel at a time, then close the window. Then
`calibrate.py drive` prints **two** numbers, `ticks_per_rev` and `max_wheel_speed`; pass both.

## Stage 6: the mission without the arm

```bash
# the legs only: no pile search (face x, lane y in arena metres)
ros2 launch cac_rover rover_autonomy.launch.py ... max_wheel_speed:=... track_scale:=... \
    mission:=true pile:=7.6,2.5
# choose the dump site: metres RIGHT,FORWARD from the starting corner (README)
#   ... mission:=true pile:=7.6,2.5 dump:=4.25,1.0
# then with the pile search
ros2 launch cac_rover rover_autonomy.launch.py ... mission:=true
ros2 topic echo /mission/status
python3 scripts/run_report.py ~/cac_runs/real/<date_time>   # afterwards
```

**Pass:** it anchors, drives to the pile look-outs, finds the pile, stops at the dig spot,
drives back to the berm and stops short of it, without touching a boulder or entering a
crater. Read `report.md`: time per phase, safety events, and tag fix vs pose estimate (the
error you can see without ground truth). In the sim, boulder scrapes started at about 0.13 m
of position error.

## Stage 7: dig by hand in real sand

Park at the pile face with the arm driver running, and step through the dig cycle with
`arm_cli.py pose ...`: `carry`, `dig`, drive forward about 0.2 m by teleop, then `curl`,
`raise`, `carry`, `lift`, `pour`, `lift`, `carry`.

**Pass:** sand ends up in the hopper, and none of the moves stalls a servo. The sim dug 5 cm
cubes, not sand, so this is where the dig poses will most likely change. `save-pose` what
works.

## Stage 8: the full mission with the arm

```bash
ros2 launch cac_rover rover_autonomy.launch.py ... arm:=servo \
    arm_port:=/dev/ttyUSB1 arm_start_pose:=stow mission:=true
```

Start with `scoops:=1 cycles:=1`. Watch `/arm/status` and `/mission/status`.

**Not ready yet:**
- **The hopper gate is not wired into the software.** The gate has a servo, but nothing on
  the robot listens to the mission's gate commands (`/hopper/gate_cmd`) yet, so the hopper
  will not empty at the berm;
- in the sim, runs still go past 600 s (the first cycle's carry estimate is too short for
  this robot), and on the way back the rover scraped boulders when its position was 0.13-0.19 m off.

**Pass:** one full cycle: dig, carry, unload at the berm, inside 600 s, with no boulder or
crater contact.

## What to send back after a test day

For each run: the launch command, the run folder (`~/cac_runs/real/<date_time>/`, with
`report.md`), what happened in a sentence, and photos of anything odd (a pose touching the
chassis, map streaks in RViz, where it stopped).
