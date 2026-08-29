"""Autonomous mission demonstration."""

from __future__ import annotations

import numpy as np

from src.navigator import Waypoint, WaypointMission
from src.simulation import DroneSimulation
from src.telemetry import FlightLog
from src.visualization import FlightVisualizer


def run_autonomous_mission() -> None:
    """Run an autonomous waypoint mission."""
    sim = DroneSimulation()
    log = FlightLog(mission_name="autonomous_square")
    visualizer = FlightVisualizer(sim, max_history=300)

    # Define a square mission: 5m x 5m at 3m altitude
    waypoints = [
        Waypoint([0.0, 0.0, 3.0], yaw=0.0, hold_time=1.0),
        Waypoint([5.0, 0.0, 3.0], yaw=1.57, hold_time=1.0),
        Waypoint([5.0, 5.0, 3.0], yaw=3.14, hold_time=1.0),
        Waypoint([0.0, 5.0, 3.0], yaw=-1.57, hold_time=1.0),
        Waypoint([0.0, 0.0, 3.0], yaw=0.0, hold_time=1.0),
    ]
    mission = WaypointMission(waypoints)

    print("Starting autonomous square mission...")
    print(f"Total waypoints: {len(waypoints)}")
    print()

    # Run mission
    max_steps = 20000
    for step in range(max_steps):
        if mission.is_complete:
            print("\nMission complete!")
            break

        sim.step()
        visualizer.update()

        # Log telemetry
        log.add_frame(
            sim.simulation_time,
            sim.drone.position,
            sim.drone.velocity,
            sim.drone.rpy,
            sim.drone.angular_velocity,
            sim.drone.thrust,
            sim.controls,
            metadata={
                "waypoint_idx": mission.current_waypoint_index,
                "autonomous": sim.autonomous_mode,
            },
        )

        # Print status every 60 steps
        if step % 60 == 0:
            current_wp = mission.get_current_waypoint()
            wp_pos = current_wp.position if current_wp else "COMPLETE"
            print(
                f"Step {step:5d} | Time {sim.simulation_time:6.2f}s | "
                f"Pos ({sim.drone.position[0]:6.2f}, {sim.drone.position[1]:6.2f}, {sim.drone.position[2]:5.2f}) | "
                f"Target {wp_pos}"
            )

    # Print flight summary
    print("\nFlight Summary:")
    summary = log.get_summary()
    for key, value in summary.items():
        if isinstance(value, float):
            print(f"  {key}: {value:.2f}")
        else:
            print(f"  {key}: {value}")

    # Display flight path visualization
    print("\nGenerating visualization...")
    visualizer.render_static(title="Autonomous Square Mission")


def run_altitude_hold_demo() -> None:
    """Demonstrate altitude hold with attitude changes."""
    sim = DroneSimulation()
    log = FlightLog(mission_name="altitude_hold_demo")

    # Takeoff to 5m, then do some maneuvers
    waypoints = [
        Waypoint([0.0, 0.0, 5.0], yaw=0.0, hold_time=2.0),
        Waypoint([3.0, 0.0, 5.0], yaw=1.57, hold_time=1.0),
        Waypoint([3.0, 3.0, 5.0], yaw=3.14, hold_time=1.0),
        Waypoint([0.0, 0.0, 2.0], yaw=0.0, hold_time=1.0),
    ]
    mission = WaypointMission(waypoints)

    print("Starting altitude hold demonstration...")
    print()

    max_steps = 15000
    for step in range(max_steps):
        if mission.is_complete:
            print("\nDemo complete!")
            break

        sim.step()

        log.add_frame(
            sim.simulation_time,
            sim.drone.position,
            sim.drone.velocity,
            sim.drone.rpy,
            sim.drone.angular_velocity,
            sim.drone.thrust,
            sim.controls,
        )

        if step % 60 == 0:
            current_wp = mission.get_current_waypoint()
            if current_wp is not None:
                altitude_error = current_wp.position[2] - sim.drone.position[2]
                print(
                    f"Time {sim.simulation_time:6.2f}s | "
                    f"Altitude {sim.drone.position[2]:5.2f}m | "
                    f"Error {altitude_error:5.2f}m | "
                    f"Thrust {sim.drone.thrust:.2f}"
                )

    print("\nFlight Summary:")
    summary = log.get_summary()
    for key, value in summary.items():
        if isinstance(value, float):
            print(f"  {key}: {value:.2f}")
        else:
            print(f"  {key}: {value}")


if __name__ == "__main__":
    import sys

    if len(sys.argv) > 1 and sys.argv[1] == "altitude":
        run_altitude_hold_demo()
    else:
        run_autonomous_mission()

# Mission demo shows real-time waypoint following with telemetry