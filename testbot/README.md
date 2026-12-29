# cac_rover on the small test bot

Runs the repo's tag localizer, safety monitor, Nav2 and drive-only mission on the 30 x 15 cm test bot from
[diganta121/webots_test_rover](https://github.com/diganta121/webots_test_rover/tree/nav/realsense-explorer), with no RealSense.
The computer is the Ubuntu 24.04 / ROS 2 Jazzy laptop.

**Status: full mission tested only against the fake hardware. On the bot, sensors and the motor link have been
checked once; the wheels have not yet been driven successfully.**

## Setup and build

ROS 2 Jazzy. The repo is a colcon package (`cac_rover`), so put a symlink to it in a workspace's `src`:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/ws/src && ln -s /home/dig/cac_rover ~/ws/src/cac_rover
cd ~/ws && colcon build --packages-select cac_rover
source install/setup.bash
```

The install copies `testbot/` into the share directory, so after editing any file in it, run `colcon build` again.
The launch file reads from there.

## Run without hardware

```bash
ros2 launch cac_rover testbot.launch.py fake:=true mission:=true
```

`fake:=true` starts `testbot/scripts/fake_testbot.py` (fake motor board, sensor board and tag camera) and points both
bridges at it on 127.0.0.1. ROS discovery stays on this computer.

What to expect:
- The bot turns in place for about 20 to 25 s while it looks for the tags.
- The mission runs for about 140 s and ends after the unload stop.
- `no /nav/rgb_cloud_fine frame` warnings are normal. The test bot has no RealSense, so that cloud never arrives.

Stop with Ctrl-C.

Tests (from the repo root, no hardware):

```bash
python3 -m pytest testbot/tests -q
```

## Run with teleop

**Stop any other robot stack first.** The test repo's `rover.sh` uses the same boards, topic names and TF frames, so
the two cannot run together (the sign is a flood of `TF_OLD_DATA` warnings):

```bash
cd ~/webots_test_rover/caterpillar_autonomy && bash scripts/rover.sh down
```

Put the **wheels off the ground**, plug in the sensor board (USB) and switch the motor battery on. No camera is
needed for teleop; the camera node's error can be ignored.

Terminal 1, the bot (wait for `guard: all inputs fresh, motion allowed`):

```bash
cd ~/ws && source install/setup.bash
ros2 launch cac_rover testbot.launch.py
```

Terminal 2, the keyboard (keep this terminal focused and hold a key):

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=1.0
```

`i` forward, `,` backward, `j` left, `l` right, `k` stop. Letting go stops the wheels after about 0.5 s. `q` and `w`
raise the speed.

Terminal 3, emergency stop (type it in advance; `data: false` releases it):

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /estop std_msgs/msg/Bool '{data: true}'
```

### If the wheels do not move

```bash
ros2 topic echo /rover/status --once
```

| Status starts with | Meaning |
|---|---|
| `GUARD STOP: ...` | a sensor or transform is missing; it names which |
| `GUARD LATCHED` | send `/estop` true, then false |

To check wheel directions without the sensor board, **with raised wheels only** (no sensor checks, no front stop):

```bash
ros2 launch cac_rover testbot.launch.py guard:=false front_stop:=0
```

**Open problem (seen on the bot):** the sensor board sometimes sends nothing after connecting to Wi-Fi. The sensor
bridge then reopens the port every 5 s of silence, which restarts the board, so it loops
(`SENSOR_BOARD_BOOT ... no data for 5 s; retrying`) and the guard reports `/scan never seen`. The cause is not known
yet.

## Hardware, one step at a time

Stop the wheels at any time with:

```bash
ros2 topic pub --once /estop std_msgs/msg/Bool '{data: true}'
```

`/estop` true holds the wheels stopped until it is set to false.

**Setting `/estop` back to false moves the bot at once if the mission or a Nav2 goal is still active.** Press Ctrl-C in
the launch terminal first, and release `/estop` only when you want it to drive on.

Flashing is not needed if the boards already run the test repo's sketches: `motor_esp32_test` on the motor board and
`lidar_imu_esp32` on the sensor board (`caterpillar_autonomy/firmware/`). Point the launch at the
hardware with these arguments:
- `motor_port`: default `tcp://192.168.1.28:8888` (Wi-Fi). Give a serial device path instead if the board is on USB.
- `sensor_port`: default `auto` (the first CH340). Or give the device path.
- `camera_device`: default empty, which selects the camera named "USB Video". Or give `/dev/v4l/by-id/...` or a number.

**Step 1: sensors and tags only. Motor battery OFF.** The launch starts the motor bridge too, so the wheels must be
unable to move.

```bash
ros2 launch cac_rover testbot.launch.py
```

Check: `/scan`, `/imu/data`, `/camera/image_raw` and `/rover/status` are publishing. A tag in view gives the `arena -> map`
TF. Stop: Ctrl-C.

**Step 2: wheels raised.** Motor battery ON, bot's wheels off the floor. Start the same launch, then in another terminal:

```bash
ros2 topic pub -r 5 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}}'     # forward
ros2 topic pub -r 5 /cmd_vel geometry_msgs/msg/Twist '{angular: {z: 0.5}}'    # left
```

Check: each wheel direction matches the command. Publish `/estop` true and the wheels stop. Then pull the Wi-Fi link:
the wheels stop. `/cmd_vel` must keep arriving (`-r 5`) or the bridge stops the wheels.

The guard (next section) is on here too: the wheels turn only while the sensor board, EKF and SLAM all deliver, so check it as
well: unplug the sensor board while the wheels turn, and they stop. Keep the space in front of the nose clear, or
forward is blocked. To turn the wheels without the sensor board, start with `guard:=false front_stop:=0`. Use that
with raised wheels only.

**Step 3: on the floor, clear space.**
1. Minimum PWM and speed: drive a short straight run and a turn with the `/cmd_vel` commands from step 2. Check the speed
   and the turn against the calibration below. Stop with `/estop`.
2. One Nav2 goal: send a single goal in RViz (`rviz:=true` starts it) within the arena. Check the bot reaches it.
   Stop with `/estop`.
3. The mission, with the pile position:

   ```bash
   ros2 launch cac_rover testbot.launch.py mission:=true pile:=3.25,0.5
   ```

   `pile:=X,Y` is the arena position (m) of the pile's west face and its lane. `3.25,0.5` is the default: the
   excavation point plus the nose and face gap. The mission starts `mission_delay` s (default 20) after launch. Stop with
   `/estop`.

## Guard: when the bridge refuses to move

The mission and Nav2 use the last known position without looking at its age. So `testbot_bridge.py` stops the wheels at
once, and ignores `/cmd_vel`, when one of these is older than its limit. The reason is in the log and at the front of
`/rover/status` (`GUARD STOP: /scan 0.9 s old; ...`).

| Input | Limit (bridge parameter) |
|---|---|
| `/scan` | 0.8 s (`scan_timeout`) |
| `/imu/data` | 0.3 s (`imu_timeout`) |
| `/odometry/filtered`, TF `odom -> base_footprint` | 0.5 s (`odom_timeout`) |
| TF `map -> odom` | 0.8 s (`tf_timeout`) |
| `/camera/camera_info` | 2.0 s (`camera_timeout`). Required with `mission:=true`, otherwise only after it was seen once |
| TF `arena -> map` | 0.8 s (`tf_timeout`), only after it was seen once: the mission has to turn to find the tags first |

- Short outage: motion resumes by itself after everything was fresh for 1 s (`guard_settle`), with the next `/cmd_vel`.
- Outage over 5 s (`guard_latch`) while something wanted to move: the wheels stay off (`GUARD LATCHED`), because the
  mission's timeouts kept running and it may be in another step by then. Ctrl-C and start again. To carry on instead,
  send `/estop` true, then false; the bot then moves at once.
- If the bridge, sensor bridge, EKF, slam_toolbox, robot_state_publisher or safety monitor exits, the whole launch
  shuts down and the wheels stop.
- Camera dropout (it falls off USB now and then): the wheels pause, the camera node reopens it every second, and
  motion resumes by itself. Only after 30 s (`camera_latch`) does the stop latch. The mission's own timeouts keep
  running during a pause. If the kernel cannot enumerate the camera any more, unplug it and plug it back in.
- `guard:=false` (launch argument) switches the age checks off.

**Front stop.** Forward motion is blocked while the LiDAR sees something within 0.12 m of the nose (`front_stop:=...` in
the launch, 0 = off), over the body width plus 2 cm each side (`front_margin`, bridge parameter). Turning and reversing
stay possible. It is a last resort, not obstacle avoidance:
- A scan can be about 0.35 s old when it counts. At 0.10 to 0.15 m/s the bot covers 3 to 5 cm in that time, so about
  7 cm are left, minus the real braking distance (not measured).
- The LiDAR is 12 cm above the floor and sees nothing lower or higher than that.
- From -4 to -12 deg (just right of the middle) returns under 0.25 m are filtered out as parts of the bot. Something
  thinner than about 4 cm there is seen only in a 2 cm strip before it disappears, and can be missed. Once seen it stays
  blocked until the bot backs off 3 cm or turns about 9 deg.

**IMU restarts.** The BNO055 starts again at yaw 0 after a reset or replug. `sensor_bridge.py` leaves out that step (also
any step after more than 1 s of silence, or faster than the bot can turn), so the heading goes on where it was. A
rotation made during more than 1 s of silence is lost, also if you turn the bot by hand.

## Calibration (from the test repo)

Sources: `config/robot.yaml` (`bots.testbot`), then the laptop's `config/user_overrides.yaml` `testbot:` block, which wins.

| Value | Number |
|---|---|
| Outline / wheel radius / track | 0.30 x 0.15 m / 0.025 m / 0.10 m |
| Motors: minimum PWM, pulse on / off | 175, 0.18 s / 0.30 s |
| Turning: PWM, rate it gave | 205, 1.121 rad/s |
| Speed at PWM 255 | 0.30 m/s (not verified) |
| Motor inverts and side swap | all off |
| LiDAR | mirrored, yaw 8 deg, 0.15 to 4.0 m |
| LiDAR blind sectors (parts of the bot) | -8 +/- 4 deg under 0.25 m; 173 +/- 4 deg under 0.20 m |
| IMU gyro | sends deg/s: scale 0.017453 |
| Camera | 1280 x 720, `config/camera_calibration.yaml` |
| Camera mount (guessed in the source) | 0.12 m ahead, 0.10 m up, level |
| Tags | tag36h11, 18 cm black square, centre 0.12 m up |

Left out on purpose: `imu.yaw_scale: 0.8096` (the test repo's notes say to set it to 1.0) and tag 3 (its position is made up).

## Camera and tag mounting

If the camera sits tilted or a tag hangs turned, the localizer rejects every view (`/localization/status` shows
`"rejected": "geometry"`). Measure both once instead of re-hanging: put the bot where it sees **all** tags, stop the
launch, then

```bash
python3 ~/cac_rover/testbot/scripts/calibrate_camera.py --camera-height 0.17   # measured, lens above the floor
cd ~/ws && colcon build --packages-select cac_rover
```

It writes `config/camera_mount.yaml`, which the launch reads. Run it again after moving the camera or a tag.
Tag positions and heights must still match `config/arena_testbot.yaml`.

## The course

`config/arena_testbot.yaml`, about 4 x 3 m. With `flip_v: true` (your setting) its x, y and facing are used as they are:
x towards excavation, y towards dump, yaw counter-clockwise from +x.

| Thing | x, y (m) | Faces |
|---|---|---|
| Start (bot in the middle of a 1 x 1 m zone) | 0.5, 0.5 | +x |
| Tag 0 | 0.05, 0.25 | +x |
| Tag 1 | 0.047, 0.946 | +x |
| Tag 2 | 0.591, -0.094 | +y |
| Excavation point | 3.0, 0.5 | |
| Dump point | 0.6, 2.05 | |

## Layout of this folder

The sim sync (`tools/sync_from_cac_sim.sh`) does not touch `testbot/`. Outside it only `CMakeLists.txt` changes.

| Path | What |
|---|---|
| `scripts/testbot_bridge.py` | `rover_bridge.py` over Wi-Fi, with minimum PWM, pulsing, lost-link stop, guard and front stop |
| `scripts/sensor_bridge.py` | sensor board to `/scan` and `/imu/data` |
| `scripts/webcam_node.py` | camera to `/camera/image_raw` and `/camera/camera_info` |
| `scripts/testbot_arena.py`, `scripts/run_shared.py` | run the shared scripts with the small course's numbers, without editing them |
| `scripts/fake_testbot.py` | fake motor board, LiDAR and tag camera |
| `urdf/`, `config/`, `launch/` | robot model, Nav2 / slam_toolbox / EKF settings, launch file |
| `tests/` | `python3 -m pytest testbot/tests -q` |

## Names every part agrees on

| Topic | Type | From |
|---|---|---|
| `/cmd_vel`, `/estop` | Twist, Bool | Nav2, mission, you |
| `/odom` (no TF), `/rover/status` | Odometry, String | bridge |
| `/scan` (frame `lidar_link`) | LaserScan | sensor bridge |
| `/imu/data` (frame `imu_link`) | Imu | sensor bridge |
| `/camera/image_raw`, `/camera/camera_info` (frame `camera_optical_frame`) | Image, CameraInfo | webcam node |
| `/odometry/filtered` and TF `odom -> base_footprint` | | EKF |
| TF `map -> odom`, `/map` | | slam_toolbox |
| TF `arena -> map` | | marker_localizer |

Robot frames: `base_footprint`, `pivot_link` (at `base_footprint`), `lidar_link`, `imu_link`, `camera_link`, `camera_optical_frame`.

## Known unverified / watch for

- Speed at PWM 255 (0.30 m/s) is not measured. The turn calibration (1.121 rad/s) may have been made with pulsing. If it
  was made with continuous drive, real motion is about 0.375 x the commanded speed.
- The shared localizer has no sub-pixel corner refinement, so one tag can be about 11 cm off.
- The fake has no slip or inertia, so it says nothing about real traction or stopping distance.
- The serial path and the real camera capture are untested.
- The guard's limits fit the fake's 6 Hz LiDAR and this laptop. False stops on the bot show in the log as `GUARD STOP`.
- A goal counts as reached within 0.25 m.
- The anchor turn takes place at the start of the mission.
- No encoders: position rests on commanded speed, the IMU and LiDAR matching, so it may drift badly.
- A pass here says nothing about the depth-camera code (RTAB-Map, crater detector, wall mask, pile finder).
- The LiDAR sees the room's walls. That is fine for this bot and not allowed for the competition rover.
- Known issue in the shared mission, not fixed there: drive-only mode places Nav2 goals with a 0.30 m pivot offset,
  while `cac_bot`'s URDF says 0.035 m. The test bot sets its own (0).
