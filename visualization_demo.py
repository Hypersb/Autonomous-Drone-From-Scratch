"""Visualization and telemetry analysis demo."""

from __future__ import annotations

import numpy as np

from src.navigator import Waypoint, WaypointMission
from src.simulation import DroneSimulation
from src.telemetry import FlightLog
from src.visualization import FlightVisualizer


def run_and_visualize_mission() -> None:
    """Run a mission and display the flight path visualization."""
    sim = DroneSimulation()
    log = FlightLog(mission_name="figure8_pattern")
    visualizer = FlightVisualizer(sim, max_history=500)

    # Figure-8 pattern mission
    waypoints = [
        Waypoint([0.0, 0.0, 3.0], yaw=0.0, hold_time=0.5),
        Waypoint([4.0, 2.0, 3.0], yaw=0.785, hold_time=0.5),
        Waypoint([4.0, -2.0, 3.0], yaw=-0.785, hold_time=0.5),
        Waypoint([0.0, -4.0, 3.0], yaw=-1.57, hold_time=0.5),
        Waypoint([-4.0, -2.0, 3.0], yaw=-2.356, hold_time=0.5),
        Waypoint([-4.0, 2.0, 3.0], yaw=2.356, hold_time=0.5),
        Waypoint([0.0, 4.0, 3.0], yaw=1.57, hold_time=0.5),
        Waypoint([4.0, 2.0, 3.0], yaw=0.785, hold_time=0.5),
        Waypoint([0.0, 0.0, 3.0], yaw=0.0, hold_time=0.5),
    ]
    mission = WaypointMission(waypoints)

    print("Running figure-8 mission for visualization...")
    print()

    max_steps = 25000
    for step in range(max_steps):
        if mission.is_complete:
            print("Mission complete!")
            break

        sim.step()
        visualizer.update()

        log.add_frame(
            sim.simulation_time,
            sim.drone.position,
            sim.drone.velocity,
            sim.drone.rpy,
            sim.drone.angular_velocity,
            sim.drone.thrust,
            sim.controls,
        )

        if step % 100 == 0:
            print(f"Step {step:6d} | Time {sim.simulation_time:7.2f}s | {visualizer.get_status_string()}")

    print("\n" + "=" * 80)
    print("FLIGHT SUMMARY")
    print("=" * 80)
    summary = log.get_summary()
    for key, value in summary.items():
        if isinstance(value, list):
            print(f"  {key}: {value}")
        elif isinstance(value, float):
            print(f"  {key}: {value:.3f}")
        else:
            print(f"  {key}: {value}")

    # Compute flight statistics
    print("\nFLIGHT STATISTICS")
    print("=" * 80)
    positions = log.get_position_history()
    velocities = log.get_velocity_history()
    times = log.get_time_history()

    if len(positions) > 1:
        # Distance metrics
        total_distance = 0.0
        for i in range(1, len(positions)):
            total_distance += np.linalg.norm(positions[i] - positions[i - 1])

        # Velocity metrics
        speed_magnitude = np.linalg.norm(velocities, axis=1)
        max_speed = float(np.max(speed_magnitude))
        avg_speed = float(np.mean(speed_magnitude))

        # Altitude metrics
        altitude = positions[:, 2]
        altitude_std = float(np.std(altitude))

        print(f"  Total distance traveled: {total_distance:.2f} m")
        print(f"  Max speed: {max_speed:.2f} m/s")
        print(f"  Average speed: {avg_speed:.2f} m/s")
        print(f"  Altitude stability (std dev): {altitude_std:.4f} m")
        print(f"  Total flight time: {times[-1] - times[0]:.2f} s")

    # Display 3D visualization
    print("\n" + "=" * 80)
    print("Generating 3D flight path visualization...")
    print("=" * 80)
    visualizer.render_static(title="Figure-8 Mission Flight Path")


def analyze_telemetry(log_file: str | None = None) -> None:
    """Analyze a flight telemetry log."""
    if log_file is None:
        print("Running quick mission for analysis...")
        sim = DroneSimulation()
        log = FlightLog(mission_name="quick_test")

        waypoints = [
            Waypoint([2.0, 0.0, 4.0], hold_time=0.0),
            Waypoint([2.0, 2.0, 4.0], hold_time=0.0),
            Waypoint([0.0, 0.0, 3.0], hold_time=0.0),
        ]
        mission = WaypointMission(waypoints)

        for _ in range(5000):
            if mission.is_complete:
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
    else:
        print(f"Would load telemetry from {log_file}")
        return

    print("\nTelemetry Analysis")
    print("=" * 80)

    positions = log.get_position_history()
    velocities = log.get_velocity_history()
    times = log.get_time_history()

    print(f"Total frames: {len(log.frames)}")
    print(f"Flight duration: {times[-1] - times[0]:.2f} seconds")

    # Position statistics
    print("\nPosition (m):")
    print(f"  X range: [{positions[:, 0].min():.2f}, {positions[:, 0].max():.2f}]")
    print(f"  Y range: [{positions[:, 1].min():.2f}, {positions[:, 1].max():.2f}]")
    print(f"  Z range: [{positions[:, 2].min():.2f}, {positions[:, 2].max():.2f}]")

    # Velocity statistics
    print("\nVelocity (m/s):")
    print(f"  X range: [{velocities[:, 0].min():.2f}, {velocities[:, 0].max():.2f}]")
    print(f"  Y range: [{velocities[:, 1].min():.2f}, {velocities[:, 1].max():.2f}]")
    print(f"  Z range: [{velocities[:, 2].min():.2f}, {velocities[:, 2].max():.2f}]")

    speed = np.linalg.norm(velocities, axis=1)
    print(f"  Speed (magnitude): min={speed.min():.2f}, max={speed.max():.2f}, avg={speed.mean():.2f}")


if __name__ == "__main__":
    import sys

    if len(sys.argv) > 1 and sys.argv[1] == "analyze":
        analyze_telemetry()
    else:
        run_and_visualize_mission()

# Visualization includes real-time path plotting during mission