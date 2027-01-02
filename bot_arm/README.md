# bot_arm: CAC bot model + 270° arm servos

From `~/Downloads/BOT_URDF.zip` (Fusion 360 export, ROS 1), converted to ROS 2 by
`tools/import_fusion.py` (re-run it after a new export).

| ROS joint | Fusion name | Servo ch | Moves |
|---|---|---|---|
| `arm_yaw` | Revolute 16 | 0 | arm base, about z |
| `arm_shoulder` | Revolute 17 | 1 | arm_2 → arm_3, about ~y |
| `arm_elbow` | Revolute 18 | 2 | arm_3 → arm_4, about ~y (axis sign opposite to shoulder/wrist) |
| `arm_wrist` | Revolute 21 | 3 | collector, about ~y |
| `gate_slide` | Slider 13 | none | gate, 0–0.13 m (no servo yet) |
| `wheel_{front,rear}_{left,right}` | Revolute 8–11 | none | wheels |

**Frames.** In the Fusion frame the robot drives along +y: the wheel axles run
along x, and the gate and mast post are on the +y face. The importer adds a root
`base_footprint` on the ground with **+x = forward** (ROS convention), and turns
`base_link` (the Fusion frame) −90° about z, 0.15 m up.

**Zero = the CAD pose:** the arm is stretched straight out horizontally to the
**right** of the robot, mounted above the front-right wheel. The URDF limits are
±135°, which is the servo's 270° travel, so **joint 0 = servo centre = 1500 µs**
(with the 500–2500 µs default).

Signs in the URDF: `yaw` + turns the arm from the right side towards the front
(+90 = forward), `shoulder` + lifts, `elbow` + folds down, `wrist` + tips the
collector up.

| Pose | Angles (yaw, shoulder, elbow, wrist) | Notes |
|---|---|---|
| `zero` | 0, 0, 0, 0 | straight out right; shoulder holds ~178 kg·cm |
| `front` | 90, 0, 0, 0 | straight out forward; same torque |
| `stow` | 90, 90, 120, −105 | folded, facing forward, 0.46 m tall, ~43 kg·cm |
| `tuck` | 120, 90, 135, −60 | **for driving**: every arm point inside y −0.253 m (the chassis is ±0.26), 0.43 m ahead, 0.46 m tall, ~36 kg·cm |
| `dig` | 90, −14, 106, 110 | collector 0.39–0.48 m ahead, floor flat 15 mm below grade; drive forward into the pile |
| `curl` | 90, −14, 106, 135 | wrist up in place: the floor comes up under the load |
| `raise` | 90, 0, 106, 135 | out of the pile, teeth up 29° |
| `carry` | 90, 90, 135, 120 | raised ~0.36 m in front, tipped back 75°; ~46 kg·cm |
| `lift` | 20, 105, −70, −85 | over the hopper, teeth straight up; ~84 kg·cm |
| `pour` | 20, 105, −70, 5 | collector rolled upside down: the load drops into the hopper |

Torques come from the CAD masses (see "Masses"). The dig cycle (`dig` → `curl` → `raise` →
`carry` → `lift` → `pour` → `lift` → `carry`) dumps over the shoulder like a backhoe,
because the wrist's ±135° cannot keep the collector upright over the hopper. Safe routes
between poses: `tuck` ↔ `carry`, `tuck` ↔ `lift`, `tuck` → `stow` (not `stow` → `tuck`);
leave `stow` through `lift`. The dig poses were set in the Gazebo sim, not on the real arm:
**check each one with `arm_cli.py check <pose>` and then slowly on the robot** before a mission.

## Build and run
```bash
cd ~/cac_ws && colcon build --symlink-install --base-paths src/bot_arm --packages-select bot_arm
source install/setup.bash
ros2 launch bot_arm arm.launch.py                       # no hardware: sliders + RViz
ros2 launch bot_arm arm.launch.py backend:=serial port:=/dev/ttyUSB0   # ESP32 (firmware/servo_esp32)
ros2 launch bot_arm arm.launch.py backend:=pca9685     # PCA9685 on Jetson I2C (pip install smbus2)
```
Options: `gui:=false`, `rviz:=false`, and `start_pose:=zero` to go to zero at start.
The servos stay limp until the first command if `start_pose` is not set.

## Commands
```bash
ros2 run bot_arm arm_cli.py zero                    # all to 0
ros2 run bot_arm arm_cli.py set shoulder 30 elbow -45
ros2 run bot_arm arm_cli.py jog wrist -5
ros2 run bot_arm arm_cli.py pose <name>
ros2 run bot_arm arm_cli.py save-pose <name>        # current angles -> calibration.yaml
ros2 run bot_arm arm_cli.py trim elbow 2.5          # move elbow's zero +2.5 deg (adds up)
ros2 run bot_arm arm_cli.py flip shoulder           # servo turns the wrong way
ros2 run bot_arm arm_cli.py relax                   # pulses off (arm falls if loaded!)
ros2 run bot_arm arm_cli.py status | list
ros2 run bot_arm arm_cli.py check stow              # offline: torque/height/contacts, nothing moves
ros2 run bot_arm arm_cli.py check shoulder 30 elbow 60
```
From other code: publish `sensor_msgs/JointState` (radians) on `/arm/command`,
or a pose name (`std_msgs/String`) on `/arm/pose`.

## On the rover and in the sim

The driver is the same everywhere; only the backend and who publishes the robot model change.

| Where | Launch | Backend | Robot model |
|---|---|---|---|
| Bench, arm alone | `ros2 launch bot_arm arm.launch.py backend:=serial port:=...` | serial / pca9685 / none | this package's `urdf/bot.urdf` (own robot_state_publisher) |
| Real rover | `ros2 launch cac_rover rover_autonomy.launch.py arm:=servo arm_port:=...` | esp32_arm | cac_rover's `cac_bot arm:=servo`; this launch runs with `rsp:=false` |
| Gazebo | `ros2 launch cac_sim autonomy.launch.py arm:=servo` | gazebo (`sim:=true`) | cac_sim's; joint angles go to the gz position controllers |

`rsp:=false` leaves out this package's robot_state_publisher, so the whole robot's launch
can publish the model; the driver's `/joint_states` (the commanded angles) moves the arm
joints in it. The autonomous mission (`autonomous_mission.py --arm servo`) sends pose names
on `/arm/pose`, reads `/arm/status`, and works out the collector's reach and lane offset from
`arm_model.py` and the poses here, so a pose changed in `calibration.yaml` moves the mission's
dig stop with it. In the `cac_rover` repo this package is the folder `bot_arm/`;
`jetson_setup.sh` links it into `~/cac_ws/src` and builds it.

## The real arm board (backend `esp32_arm`)

The arm's ESP32 runs the team's `ESP32_2_Servos_Only`. It takes all joints at once in its own
servo degrees, so `config/profile_esp32_arm.yaml` holds, per joint,
`board angle = zero_at + direction * joint angle`, the measured limits, poses inside those
limits, and the gate's angles. `BOT_ARM_PROFILE=esp32_arm` makes any other program (the
mission, a sim run) use the same file.

1. Arm straight out in front, hands clear: the board JUMPS it there on its first move.
2. `ros2 launch bot_arm arm.launch.py backend:=esp32_arm port:=/dev/serial/by-id/...`
3. Move one joint a few degrees and compare with RViz. Wrong way: change that joint's
   `direction` in the profile, and work its `min_deg`/`max_deg` out again from the board's limits.
   Off by a few degrees: `trim_deg` in `calibration.yaml`.
4. Gate: find the open and closed angles with the team's GATE page, write them in the profile.

The steps below (horns, 1500 us centre) are for the `serial` and `pca9685` backends.

## Zeroing the real arm (do it once per servo, and again after a horn is re-fitted)
1. **Horns off.** Power the servos and run `arm.launch.py backend:=... start_pose:=zero`.
   Every servo goes to its centre (1500 µs). Zero is the hardest pose to hold
   (arm straight out). Keep the arm supported until you know the servos can hold it.
2. **Fit each horn/link in the CAD pose:** arm straight out horizontally, each link
   in line with the one before. Get it as close as the spline teeth allow.
3. **Trim the rest:** `arm_cli.py trim <joint> <deg>` until the link is exactly
   straight. A spline tooth is ~14° on a 25T spline, so trims stay under ±7°.
4. **Direction:** `arm_cli.py set <joint> 20` and compare with RViz. If the real link
   moves the other way, run `arm_cli.py flip <joint>`. Check every joint; the elbow
   axis in the URDF points the opposite way to the shoulder and wrist.
5. **Check `stow` and `front` on the real arm** at low speed (`max_speed_dps` is 30).
   They were computed from the CAD model only.
6. Drive to useful poses (dig, carry, dump) and `save-pose` each one.

Trims, flips and poses are saved to `config/calibration.yaml` (in the source tree
via the symlink install). Commit that file.

If a servo's real travel isn't 500–2500 µs for 270° (check its datasheet; some are
1000–2000 µs or 500–2500 µs for 180°), set `min_us`/`max_us` per servo in
servos.yaml. Otherwise the angles are scaled wrong even when zero is right.

## Collision and torque checks (`arm_model.py`, needs numpy)
Every command is checked along the exact path the slew ramp will take, from where
the servos are now. A move is **refused** (logged, shown red in the GUI,
`error` in `/arm/status`) if any arm link would:
- touch the chassis, a wheel or the gate (1.5 cm margin). The open hopper is
  allowed above its floor, so the arm can dump into it.
- touch another arm link it doesn't share a joint with (e.g. the collector
  folding onto arm_3 at elbow > ~125°),
- go more than `safety.dig_depth` (0.05 m) below the wheel bottoms.

Example: from zero, `set yaw 135` is refused at yaw 124°, where arm_2 reaches the box.
It warns (doesn't refuse) when the arm top is over 0.75 m above the ground,
or when a pose needs more than 70 % of a servo's `torque_kgcm` (set your servos'
rating in `servos.yaml` → `pulse.torque_kgcm`, or per servo). Turn the checks
off with `safety.collision_check: false`. Joints that were never commanded are
assumed to be at 0. Shapes come from the CAD meshes. Anything mounted that isn't in
the CAD (cables, the camera) isn't checked.

## Masses
The CAD masses total **252 kg** (base_link 187 kg), from Fusion's material
densities. The rule limit is 80 kg, so they're wrong. Weigh the parts, put the masses in
`MASS_KG` in `tools/import_fusion.py`, re-run it, and rebuild. Until then the
holding torques here (178 kg·cm at the shoulder for zero) are only as good as
the arm-link CAD masses (arm_2 1.5 kg, arm_3 2.1 kg, arm_4 2.0 kg, collector 2.3 kg).

## Safety notes
- Hobby servos give no position feedback. The driver doesn't know where a servo is
  at power-up, so the **first command jumps at full speed**. Every later command
  is ramped at `max_speed_dps`. Hold or support the arm near zero when you start.
- `relax` cuts the pulses. A loaded arm then drops.
- Power the servos from their own supply, not the ESP32/Jetson 5 V. Join the grounds.
