# Arm_GUI: arm control, motion recorder and CSV player

Controls **only the arm ESP32** (`Rover_Esp32/ESP32_2_Sensors_Servos`) over USB. No ROS needed. It uses the same
protocol and serial-link code as the ROS package (`ros2_ws/src/rover_control`), so the arm behaves exactly as it does
through `mechanism_bridge`.

```bash
pip install pyserial          # (python3-tk for the window on Linux: sudo apt install python3-tk)
python arm_gui.py             # real arm
python arm_gui.py --demo      # practise with a simulated arm, no hardware
python arm_player.py arm_motion.csv --dry-run     # check a recorded motion
python arm_player.py arm_motion.csv               # play it on the real arm
```

## Using the window

1. **ENABLE ARM.** (Plan and record without the arm connected if you like; the arm only moves after this.)
2. Pose the arm: drag the three joints on the side drawing, move the sliders, or turn the **yaw knob** (top view: this
   is where the base servo points, so you can pick a scooping position around the rover).
3. Type **Time to reach (s)** and press **ADD INSTANT**. Repeat. The list on the right is the history.
   - *Time* is how long the arm takes to go from the previous instant to this one (first instant: from where the arm is).
   - **Update selected** overwrites a row with the current pose and time. **Delete**, **up/down** reorder, **Go to selected** (or double-click) moves the target there.
   - A row turns **red** if its time needs more than the **Max speed** (deg/s, top bar). Give it more time.
4. **PLAY** (optionally **Loop**). **STOP** (or Esc / Space) freezes the arm where it is. **RELEASE ARM** makes it limp.

The scoop tip position, link lengths (23 / 18 / 12 cm) and limits are drawn to scale. Grey outline = where the arm
really is; coloured = your target.

## History, export and saved files

- **Add** (ADD INSTANT) stamps each row with the date and time it was added (the "Added" column).
- **Click a row**: the arm goes to that instant (when it is enabled and Live is on). Move the sliders, then press
  **Update selected** to change it.
- The window opens on a **new, unnamed file**. Nothing is written until you press **SAVE**.
- **SAVE** asks for a name the first time, then saves to that file without asking.
- **New file** asks for a name and starts an empty history in `motions/<name>.csv`.
- Opening another file, **New file** or closing with unsaved changes asks whether to save them.
- **EXPORT (name it)** saves the history under another name in `motions/` and keeps working in that file.
- **Saved files** lists every CSV in `motions/` with its step count and last-saved time. **Click one** to load its history
  into the table; **Refresh** re-reads the folder.

## The CSV file

Written only when you save (**SAVE**, **Save as** or **EXPORT**):

```
step,yaw,shoulder,elbow,scoop,time_s
1,90,60,150,130,2
2,90,45,120,60,2
```

Angles are servo degrees. `time_s` is the time from the previous row. An optional last column `timestamp` is when the row was added. `example_motion.csv` is a sample.
`arm_player.py` reads the same file, checks it against the limits, shows the plan and the speed each step needs, then plays it.
Ctrl-C holds the arm where it is.

## Things to know

- **Firmware lock.** The arm sketch ships with `LIMITS_CONFIRMED = true`. If it is set to `false` and flashed, the board refuses every move; the window and the player say so (`LIMITS_NOT_CONFIRMED`). `--demo --locked` shows this. The angle limits in the sketch are still defaults, not measured on your arm: move slowly the first time.
- **ENABLE ARM sends the arm to the home pose:** every joint at its centre (yaw 135, shoulder 135, elbow 200, scoop 135), which draws as all three links in one straight horizontal line pointing forward. The first enable after the ESP32 powers up makes the servos **jump** there at once, so put the arm there first. Later enables move there at the speed limit. `arm_player.py` waits until the arm is at home before it starts playing.
- **The spare 5th servo is never moved.** Speed is limited on the board (default 60 deg/s here; the board's own range is 5 to 120). The host paces the motion at 20 updates per second with straight-line timing between instants.
- **The servos are 270-degree servos.** Limits as measured on the arm: yaw 45..225 (135 = straight ahead), shoulder 16 (forward) to 180 (backward), elbow 30 (backward) to 260 (forward, centre 200), scoop 40 (back) to 250 (forward). The firmware maps 0..270 degrees to a 500..2500 us pulse (assumed).
- **The drawing's direction conventions are guesses until you check them.** `arm_config.json` holds link lengths, the angle limits (must equal the sketch tables; a test checks this) and `sign` / `offset`, which say how a servo angle turns into the link angle on screen. Assumed: shoulder 135 = pointing straight forward (horizontal), a lower angle swings it down toward the ground and a higher one raises it; for the elbow (centre 200) and scoop (centre 135) a higher angle bends forward/down, with the link in line with the one before at that centre angle. Change them until the drawing matches the real arm. Yaw: `yaw_center_deg` is straight ahead, `yaw_sign: -1` swaps left and right.
- There is no host watchdog on the board: if the program dies, the arm keeps holding its last target. The physical E-stop must cut the servo supply.

## Files

| File | What |
|---|---|
| `arm_gui.py` | The window |
| `gate_page.py`, `arm_gate.py` | The GATE page, and its settings and timing |
| `gate_history.py` | The GATE page's history and its CSV files (`gate_files/`) |
| `arm_player.py` | Plays a CSV from the command line |
| `arm_motion.py` | CSV load/save, checks, interpolation |
| `arm_kinematics.py` | Drawing geometry |
| `arm_link.py` | Serial link to the board (enable, move, hold, release, playback) |
| `arm_sim.py` | Simulated board for `--demo` and the tests |
| `arm_config.json` | Link lengths, limits, drawing calibration |
| `tests/` | `python -m pytest tests` (no hardware) |

## Verification status

Tested against a Python model of the board written from the sketch (enable, refusal, sequence numbers, clamping, timed playback, stop), and the window was driven in `--demo` mode. **Not yet run on the real arm or board.**

## Touch mode (two fingers)

The top bar has **Mode: Sliders / Touch (2 fingers)**. Sliders is the original GUI, unchanged. Touch mode is the same window,
the same history and the same file; you can switch back and forth at any time.

- **Left finger** places the start of the scoop link (the joint between the elbow link and the scoop link). The shoulder and
  elbow follow by inverse kinematics; the scoop keeps pointing the way it did. A target out of reach is pulled to the nearest
  point the arm can reach, and the servo limits always apply.
- **Right finger** turns the scoop: the scoop link points from the wrist toward that finger.
- One finger alone places the wrist. If the second finger lands to the left of the first, the roles swap (left = wrist).
- **START** starts the timer, **STOP + ADD INSTANT** stops it and adds one instant: the pose at that moment, with the time from
  START to STOP as its "time to reach". Press START and STOP once per instant. With ENABLE ARM on and Live ticked, the real arm
  follows the fingers while you drag.
- **Mouse** (no touch screen): left button = wrist, right button = scoop.
- Multi-touch on Windows is read from WM_TOUCH with ctypes (`arm_touch.py`); nothing to install. Elsewhere only the mouse works.
- Yaw is not changed by touch; use the dial or the slider.

## Scoop fix mode

**Mode: Scoop fix** holds the scoop link at a constant angle from the horizontal while you drag the joint between the
elbow and scoop links (the yellow ring) with a finger or the mouse. The shoulder and elbow follow by inverse kinematics
and the scoop servo compensates.

- The held angle is the scoop's angle when you enter the mode. Change it with the box, **Flat (0)** or **Down (-90)**.
- The move is paced to **Max speed**, so the arm trails a fast finger. Lifting the finger stops it where it is.
- At a servo or reach limit it stops rather than tipping the scoop.
- Yaw still works (dial or slider); the other three sliders are off in this mode.
- "Horizontal" comes from `sign` / `offset` in `arm_config.json` and assumes the rover is level (there is no tilt sensor
  in the loop).

## Gate and sensor-free firmware

Top left, **ARM / GATE** switches pages. The GATE page drives the 5th servo (GPIO27):

- Fill in **Upper**, **Normal** and **Lower**: an angle (0..180) *or* a PWM (500..2500 us), the other follows, and a time in
  seconds. They are saved in `gate_config.json` on that computer (not in git).
- **UPPER / NORMAL / LOWER**: the gate goes there while the button is held and back to normal when you let go.
- **GATE ACTION** (active once every value is filled in): upper, normal, lower, each for its time, ending at normal. A time of
  0 leaves that step out.
- Times count from the command, so they include the travel time, which depends on **Max speed**: 90 degrees at 60 deg/s is 1.5 s.
- **ENABLE ARM** is needed first: the board turns all five servos on together, and the arm goes to its home pose.
- **STOP** holds the arm and sends the gate to normal. If USB drops or the program is killed during a move, the board keeps
  the gate's last command (no watchdog): cut the servo supply.

**History and files** work as on the ARM page: **ADD** stores all the current gate values as a row, clicking a row puts
them back in the boxes (the gate does not move), and SAVE / New file / Save as / EXPORT / Saved files keep the rows as
CSV in `gate_files/`.

On the ARM page, the **Gate** slider moves the 5th servo (GPIO27, 0..180) while the arm is enabled. Recorded motions do not include it.

With no current sensors, flash `Rover_Esp32/ESP32_2_Servos_Only`. It has **no overload protection**: cut the servo supply if a servo jams.

## Browser version (multi-touch)

`python3 arm_web.py` serves the same window as a web page and prints its address; open it in the laptop's browser
(not through VNC, which passes only one pointer). It has the same **ARM / GATE** pages (the gate settings are shared with the window), and if the page goes quiet the
gate goes back to normal. It adds a **3-finger joints** mode where each finger drags its own
joint, and **BIGGER DRAWING** for more room between joints. Close `arm_gui.py` first: only one program can use the
serial port. "Open CSV" is the saved-files list (the `motions/` folder). If the page is hidden, closed or loses the
network, the arm holds and playback stops.
