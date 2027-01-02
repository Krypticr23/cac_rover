#!/usr/bin/env python3
"""Play a recorded arm motion (CSV from arm_gui.py) on the arm ESP32, from the command line. No GUI.

    python arm_player.py arm_motion.csv --dry-run        # check the file and show the plan, touch nothing
    python arm_player.py arm_motion.csv                  # play it on the real arm (asks for confirmation)
    python arm_player.py arm_motion.csv --demo           # play it on a simulated board
    python arm_player.py arm_motion.csv --loop 3 --yes   # repeat 3 times, no question asked

Before the first move the arm is held at wherever it is; the first instant's time is the time to get there.
Ctrl-C holds the arm where it is (it does not go limp). Exit code 0 = finished, 1 = refused or failed, 2 = bad file.
"""
import argparse
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import arm_kinematics as K       # noqa: E402
import arm_motion as M           # noqa: E402
from arm_link import ArmController, play_motion   # noqa: E402


def print_plan(cfg, instants, start, max_dps):
    speeds = M.segment_speeds(start, instants)
    print('Step   yaw shoulder elbow scoop    time   peak deg/s')
    for n, (it, sp) in enumerate(zip(instants, speeds), 1):
        flag = '   <-- faster than %g deg/s: the arm will lag' % max_dps if sp > max_dps * 1.001 else ''
        print('%4d %5.0f %8.0f %5.0f %5.0f %7.2fs %8.0f%s' % ((n,) + it.angles + (it.time_s, sp, flag)))
    print('Total %.1f s over %d steps.' % (M.total_time(instants), len(instants)))
    return [n for n, sp in enumerate(speeds, 1) if sp > max_dps * 1.001]


def parse_args(argv):
    ap = argparse.ArgumentParser(description='Play a recorded arm motion from a CSV file.')
    ap.add_argument('csv')
    ap.add_argument('--port', default='auto', help="arm ESP32 serial port, default 'auto'")
    ap.add_argument('--config', default=None, help='arm_config.json')
    ap.add_argument('--speed', type=float, default=None, help='board speed limit in deg/s (default: from the config)')
    ap.add_argument('--loop', type=int, default=1, help='how many times to play it (default 1)')
    ap.add_argument('--dry-run', action='store_true', help='check the file and show the plan only')
    ap.add_argument('--yes', action='store_true', help="don't ask before moving the real arm")
    ap.add_argument('--demo', action='store_true', help='simulated board, no hardware')
    ap.add_argument('--locked', action='store_true', help='with --demo: firmware with LIMITS_CONFIRMED=false')
    ap.add_argument('--wait', type=float, default=10.0, help='seconds to wait for the arm to connect')
    return ap.parse_args(argv)


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    cfg = K.load_config(args.config)
    try:
        instants = M.load_csv(args.csv, cfg['min_deg'], cfg['max_deg'])
    except (OSError, ValueError) as exc:
        print('Cannot use %s: %s' % (args.csv, exc))
        return 2
    max_dps = args.speed or float(cfg.get('max_speed_dps', 60))
    start = tuple(cfg['home_deg'])
    slow = print_plan(cfg, instants, start, max_dps)
    if args.dry_run:
        print('Dry run: nothing was sent.')
        return 0

    if args.demo:
        from arm_sim import SimArmBoard, sim_link_kwargs
        ctl = ArmController(cfg, **sim_link_kwargs(SimArmBoard(limits_confirmed=not args.locked)))
    else:
        ctl = ArmController(cfg, port=args.port)
    ctl.speed_dps = max(5.0, min(120.0, max_dps))
    ctl.start()
    stop = threading.Event()
    try:
        end = time.monotonic() + args.wait
        while not ctl.connected and time.monotonic() < end:
            time.sleep(0.1)
        if not ctl.connected:
            print('The arm ESP32 did not answer: %s' % (ctl.link.last_error or 'no serial port found'))
            return 1
        snap = ctl.snapshot()
        print('Connected on %s, arm state %s, angles %s' % (snap['port'], snap['state'], snap['angles']))
        if not args.yes and not args.demo:
            if snap['state'] == 'LOCKED':
                print('The servos will jump to the firmware HOME pose %s when they switch on.' % (cfg['home_deg'],))
            else:
                print('The arm will move to the home pose %s first.' % (cfg['home_deg'],))
            if slow:
                print('Steps %s are faster than the speed limit.' % slow)
            if input('Move the real arm now? Keep clear of it. [y/N] ').strip().lower() != 'y':
                print('Cancelled.')
                return 1
        ok, text = ctl.enable()
        if not ok:
            print('Not enabled: %s' % text)
            return 1
        print('Enabled, moving to the home pose %s ...' % (cfg['home_deg'],))
        if not ctl.wait_at(cfg['home_deg']):
            print('The arm did not reach the home pose (angles %s): holding.' % (ctl.snapshot()['angles'],))
            ctl.hold()
            return 1
        for lap in range(1, args.loop + 1):
            cur = ctl.snapshot()['angles']
            begin = tuple(cur[:4]) if cur else start
            last = [-1]

            def progress(t, total, pose, step):
                if step != last[0]:
                    last[0] = step
                    print('  lap %d/%d  step %d/%d  at %.1f s' % (lap, args.loop, step, len(instants), t))
            if not play_motion(ctl, begin, instants, stop, progress=progress):
                print('Stopped: the arm is holding where it is.')
                return 1
        print('Finished.')
        return 0
    except KeyboardInterrupt:
        print('\nCtrl-C: holding the arm where it is.')
        ctl.hold()
        return 1
    finally:
        ctl.close()


if __name__ == '__main__':
    sys.exit(main())
