# The team's arm tools (copy)

Copied unchanged from `MOVIS-VITC/Caterpillar_2027`, branch `arm`, commit `848daa3` (2027-01-02).
Change them there and copy again; do not edit here. Left out: `motions/backup_*`, and the rest of
`rover_control` (only the serial protocol and link that `Arm_GUI` imports are here).

- `Arm_GUI/`: window (`arm_gui.py`), browser page (`arm_web.py`), motion player (`arm_player.py`),
  recorded motions, GATE page. Its README explains them. `--demo` runs without the arm.
- `Rover_Esp32/ESP32_2_Servos_Only/`: the sketch flashed on the arm's ESP32.
  `ESP32_2_Sensors_Servos/` is the version with current sensors (a test reads its limits).

The autonomous mission does not use this GUI: `bot_arm`'s `esp32_arm` backend speaks the same
protocol to the same board. **Only one program can hold the arm's USB port**: close the GUI first.
