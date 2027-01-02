# Handoff: rover session on the Jetson, 2026-12-22

For Claude Code on the laptop. You have no access to the rover hardware from there unless it is
set up; the Jetson has the ESP32 (`/dev/rover_mcu`) and a RealSense D435i. No lidar was seen.

## Get the code first
`cac_rover` = github.com/Krypticr23/cac_rover. Today's work is pushed (2026-12-22):

    git clone https://github.com/Krypticr23/cac_rover.git && cd cac_rover && git switch invert-wheels

Work from branch `invert-wheels`. `final` only has the RR encoder sketch change.

**Danger:** `tools/sync_from_cac_sim.sh` deletes and re-copies `launch/`, `scripts/`, `config/`,
`urdf/`, `meshes/`, `bot_arm/`. Running it now would wipe today's changes (including
`scripts/encoder_gui.py`). Port them into `~/cac_sim` first.

## Changed today in cac_rover
- `swap_sides` default true; `invert_left`/`invert_right` already true.
- `ignore_encoders` (new, default `FL` in the launch files; empty in the bridge itself):
  leaves a broken encoder out of its side's mean.
- `odom_source:=mixed` (new, opt-in): EKF fuses wheels + gyro + visual odometry `vx`.
- `scripts/encoder_gui.py`: listen-only view of the four counts.
- Sketch `firmware/motor_esp32_v2`: `ENC_INV` = {false,false,false,true}.

## Rover facts
- Encoder order FL, FR, RL, RR. **FL reads 0 while its wheel turns** (check power, GPIO 13/14,
  or swap plugs with RL). FR, RL, RR agreed within 2% on a 3 s drive, counting down going forward.
- One earlier reading had RR with the opposite sign; not explained. Re-check after rewiring.
- Board answers `hw=v2`. Which sketch file is flashed was not verified.
- Values in use: ticks_per_rev 2800 (from Bot_Code, not re-measured), wheel radius 0.0845 m,
  track 0.4264 m, pwm_limit 80.

## Tested / not tested
- Tested: drive and turns on blocks; `mixed` starts and tracks with the camera, rover still.
- NOT tested: `mixed` while moving or on sand; the full `rover_autonomy` launch; anything on the
  floor; preflight; calibration; the arm.

## Next
1. Restart the bridge with `-p ignore_encoders:=FL` (manual test), then stop it.
2. Tags on the start-zone walls (0 west, 1 north), measure camera height and pitch.
3. `ros2 launch cac_rover rover_autonomy.launch.py lidar:=off odom_source:=mixed
   ticks_per_rev:=2800 camera_height:=... camera_pitch_deg:=...` (it starts its own bridge).
4. `python3 scripts/preflight.py`; wait for `/localization/status` initialized.
5. Floor, E-stop ready: teleop, then `scripts/calibrate.py direction|drive|spin --yes`,
   then `mission:=true pile:=x,y`. See `TESTING.md` (its Stage 2 bridge_test command does not
   apply the inverts or swap).

E-stop: `ros2 topic pub --once /estop std_msgs/msg/Bool '{data: true}'`

On the Jetson, after pulling: `cd ~/cac_ws && colcon build --symlink-install --packages-select
cac_rover` (the install was stale today).

## Useful work for the laptop
- Port the changes above into `cac_sim` so the sync script keeps them.
- Try `odom_source:=mixed` in Gazebo while driving, and with an encoder ignored; compare the
  drift with `wheel` against ground truth.
- Add unit tests for `ignore_encoders`.

## Other repos
- `Caterpillar_2027`, branch `bot-code` (pushed, 101c7c3): `Bot_Code/bot_bridge_counts_per_rev.py`,
  terminal keyboard drive with counts and distance. It and `rover_bridge` cannot share the port.
- `Caterpillar_2027-Embedded-Codes`: `rover_control` GUI (not the one the user meant by "bot code").
