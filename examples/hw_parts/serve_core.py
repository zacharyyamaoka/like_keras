"""A core: the station's part tree served on its attach socket until SIGTERM. Prints the address, then serves.

    bash /home/bam/like_keras/examples/hw_parts/run.sh serve_core --backend mujoco --name station_core
"""

from __future__ import annotations

import argparse
import signal
import threading

from examples.hw_parts import station
from robot_components import hardware as lkp


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", default="mujoco", choices=("mujoco", "analytical"))
    parser.add_argument("--name", default="station_core")
    args = parser.parse_args()
    hw = station.hardware_tree(args.backend)
    core = lkp.serve_hardware(hw, name=args.name)
    done = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: done.set())
    signal.signal(signal.SIGINT, lambda *_: done.set())
    core.start()
    print(core.describe()["attach"]["socket"], flush=True)
    for port, why in lkp.off_the_socket(core).items():
        print(f"off the socket: {port}: {why}", flush=True)
    done.wait()
    core.stop()
    station.close(hw)


if __name__ == "__main__":
    main()
