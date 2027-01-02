#!/bin/bash
# Start the rover. Change the settings below, save, then:
#     ./run_rover.sh            start
#     ./run_rover.sh --check    only show the dump site and the command; starts nothing

# ======================= SETTINGS: edit here =======================
# Dump site centre, metres from the starting corner (the arena corner inside the
# start zone), looking down the arena. Both positive.
DUMP_RIGHT=4.25
DUMP_FORWARD=1.0

MISSION=true          # true = the rover drives by itself; false = sensors and maps only
TIME_LIMIT=600        # s: 600 prelims, 900 the final
CYCLES=20             # most trips to make; 1 for a first test

CAMERA_HEIGHT=0.61    # m above the floor; measure again if the mount moved
CAMERA_PITCH=14       # degrees down
LIDAR=assist          # off, assist or full
ARM=false             # true = dig with the arm; false = wheels only
ARM_PORT=             # the ARM board, /dev/serial/by-id/... (not the drive board)
SCOOPS=2              # recorded scoops per trip, about 40 s each
GATE_OPEN=            # gate servo angles, 0..180 degrees. Empty = the gate does not move,
GATE_CLOSED=          #   so nothing is unloaded. Find them on the GATE page of the arm window
REAR_CAMERA=          # /dev/v4l/by-id/...-video-index0, or empty for none

EXTRA=                # anything else, e.g. EXTRA="pile:=7.6,2.5 arena:=8.9,5.0"
# ===================================================================

cd "$(dirname "$(readlink -f "$0")")" || exit 1
CHECK=false; [ "${1:-}" = --check ] && { CHECK=true; shift; }
DUMP="$DUMP_RIGHT,$DUMP_FORWARD"
ARGS=(dump:="$DUMP" mission:="$MISSION" time_limit:="$TIME_LIMIT" cycles:="$CYCLES"
      camera_height:="$CAMERA_HEIGHT" camera_pitch_deg:="$CAMERA_PITCH" lidar:="$LIDAR")
if [ "$ARM" = true ]; then
  [ -n "$ARM_PORT" ] || { echo "ARM=true needs ARM_PORT in $0. Boards plugged in:"; ls /dev/serial/by-id 2>/dev/null; exit 1; }
  ARGS+=(arm:=servo arm_port:="$ARM_PORT" scoops:=1 curls:="$SCOOPS")
  if [ -n "$GATE_OPEN" ] && [ -n "$GATE_CLOSED" ]; then ARGS+=(gate_open:="$GATE_OPEN" gate_closed:="$GATE_CLOSED")
  else echo "WARNING: GATE_OPEN / GATE_CLOSED not set: the gate will not move, nothing is unloaded"; fi
fi
[ -n "$REAR_CAMERA" ] && ARGS+=(rear_camera:="$REAR_CAMERA")
# shellcheck disable=SC2206
ARGS+=($EXTRA "$@")

if ! OUT=$(CAC_DUMP="$DUMP" python3 scripts/arena_layout.py 2>&1); then
  echo "$OUT" | tail -1; echo "Fix DUMP_RIGHT / DUMP_FORWARD in $0"; exit 1
fi
echo "$OUT" | grep -E "WARNING|^dump site"
echo "ros2 launch cac_rover rover_autonomy.launch.py ${ARGS[*]}"
$CHECK && exit 0

if [ -z "${ROS_DISTRO:-}" ]; then
  for d in jazzy humble; do [ -f /opt/ros/$d/setup.bash ] && { source /opt/ros/$d/setup.bash; break; }; done
fi
[ -f "${WS:-$HOME/cac_ws}/install/setup.bash" ] && source "${WS:-$HOME/cac_ws}/install/setup.bash"
SHARE=$(ros2 pkg prefix --share cac_rover 2>/dev/null)
if ! grep -q CAC_DUMP "$SHARE/launch/rover_autonomy.launch.py" 2>/dev/null; then
  echo "The built cac_rover is missing or too old for the dump setting. Run once:"
  echo "  cd ~/cac_ws && colcon build --symlink-install --packages-select cac_rover"; exit 1
fi
if [ "$MISSION" = true ]; then
  [ "$ARM" = true ] && echo "ARM: it JUMPS straight out to the rover's RIGHT on its first move. Keep that side clear (0.6 m)."
  read -r -p "The rover will DRIVE BY ITSELF about 30 s after this. Press Enter to start, Ctrl+C to cancel. " || exit 1
fi
exec ros2 launch cac_rover rover_autonomy.launch.py "${ARGS[@]}"
