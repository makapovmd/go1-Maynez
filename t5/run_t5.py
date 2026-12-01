"""Run the participant's odometry, marker detector and Nav2 together."""

import os
from pathlib import Path
import signal
import subprocess
import sys
from time import sleep


def main():
    root = Path(__file__).resolve().parent
    commands = [
        [sys.executable, str(root.parent / 't4' / 'odometry_node.py'),
         '--ros-args', '-p', 'use_sim_time:=true'],
        [sys.executable, str(root / 'aruco_node.py'),
         '--ros-args', '-p', 'use_sim_time:=true'],
        [sys.executable, str(root / 'posture_node.py'),
         '--ros-args', '-p', 'use_sim_time:=true'],
        ['ros2', 'launch', str(root / 'nav_launch.py')],
    ]
    stopping = False

    def stop(_signal, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    children = []
    status = 0
    try:
        for command in commands:
            children.append(subprocess.Popen(command, start_new_session=True))
        while not stopping:
            for child in children:
                if child.poll() is not None:
                    print(f'T5 process exited with code {child.returncode}: {child.args}', file=sys.stderr, flush=True)
                    status = child.returncode or 1
                    stopping = True
                    break
            sleep(0.2)
    finally:
        for child in children:
            try:
                os.killpg(child.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for child in children:
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                child.wait()
    return status


if __name__ == '__main__':
    raise SystemExit(main())
