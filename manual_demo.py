from __future__ import annotations

import math
import sys
import time

import numpy as np

from src.simulation import DroneSimulation


def maybe_key() -> str:
    try:
        import termios
        import tty

        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            ch = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)
        return ch
    except Exception:
        return ""


def main() -> None:
    sim = DroneSimulation()
    print("Manual drone demo")
    print("Controls: w/s = pitch, a/d = roll, q/e = yaw, r/f = thrust, x = exit")
    print("Press Ctrl+C to exit.")
    print()

    try:
        while True:
            roll = 0.0
            pitch = 0.0
            yaw = 0.0
            thrust = 0.55

            key = maybe_key()
            if key:
                if key in ("w", "W"):
                    pitch = 1.0
                elif key in ("s", "S"):
                    pitch = -1.0
                elif key in ("a", "A"):
                    roll = -1.0
                elif key in ("d", "D"):
                    roll = 1.0
                elif key in ("q", "Q"):
                    yaw = -1.0
                elif key in ("e", "E"):
                    yaw = 1.0
                elif key in ("r", "R"):
                    thrust = 0.9
                elif key in ("f", "F"):
                    thrust = 0.2
                elif key in ("x", "X"):
                    print("\nExiting...")
                    break

            sim.apply_controls((roll, pitch, yaw, thrust))
            sim.step()

            print(
                f"pos=({sim.drone.position[0]:6.2f}, {sim.drone.position[1]:6.2f}, {sim.drone.position[2]:6.2f}) "
                f"vel=({sim.drone.velocity[0]:6.2f}, {sim.drone.velocity[1]:6.2f}, {sim.drone.velocity[2]:6.2f}) "
                f"rpy=({sim.drone.rpy[0]:5.2f}, {sim.drone.rpy[1]:5.2f}, {sim.drone.rpy[2]:5.2f})",
                end="\r",
            )
            time.sleep(sim.dt)
    except KeyboardInterrupt:
        print("\nInterrupted by user")
    finally:
        print("Demo ended")


if __name__ == "__main__":
    main()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nDemo stopped.")

# Demo supports recording to telemetry log with -r flag