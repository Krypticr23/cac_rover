#!/usr/bin/env python3
"""
Run an unmodified shared script with the small test course's numbers.

    python3 run_shared.py <script.py> [script args..., --ros-args ...]

The script (from ../../scripts) is IMPORTED, patched (testbot_arena.apply) and
its main() called. Running the file as __main__ would execute a second copy of
it with the original constants.
"""

import importlib
import os
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import testbot_arena        # noqa: E402


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    if not argv:
        sys.exit(__doc__)
    name = os.path.splitext(os.path.basename(argv[0]))[0]
    path = os.path.join(testbot_arena.SHARED_DIR, name + '.py')
    if not os.path.isfile(path):
        sys.exit(f'run_shared: no shared script {path}')

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.utilities import remove_ros_args

    testbot_arena.apply(name)
    module = importlib.import_module(name)

    # rclpy gets the whole command line, the script's argparse only its own part
    full = [path, *argv[1:]]
    old_argv, init = sys.argv, rclpy.init
    sys.argv = remove_ros_args(full)

    def init_with_ros_args(*args, **kwargs):
        if not args:
            kwargs.setdefault('args', full)
        return init(*args, **kwargs)

    rclpy.init = init_with_ros_args
    try:
        module.main()
    except ExternalShutdownException:
        print(f'{name}: stopped (shutdown)', flush=True)
    except (KeyboardInterrupt, RuntimeError) as e:
        # as autonomous_mission's own __main__ block: Ctrl-C / launch shutdown
        if not isinstance(e, KeyboardInterrupt) and 'context' not in str(e):
            raise
        print(f'{name}: stopped (shutdown)', flush=True)
    finally:
        sys.argv, rclpy.init = old_argv, init
        # autonomous_mission returns while its spin thread is still inside rclpy; Python
        # exiting under it aborts the process ("terminate called ...", exit code -6)
        if not rclpy.ok():
            for t in threading.enumerate():
                if t.daemon and t is not threading.current_thread():
                    t.join(timeout=2.0)


if __name__ == '__main__':
    main()
