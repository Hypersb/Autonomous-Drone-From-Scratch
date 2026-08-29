"""Quick test of autonomous functionality."""

import sys

from src.navigator import Waypoint, WaypointMission
from src.simulation import DroneSimulation


def quick_test():
    """Run a quick autonomous test."""
    sim = DroneSimulation()
    
    # Simple target
    waypoints = [
        Waypoint([2.0, 0.0, 3.0], hold_time=0.0),
        Waypoint([2.0, 2.0, 3.0], hold_time=0.0),
    ]
    mission = WaypointMission(waypoints)
    
    print("Starting quick autonomous test...")
    print(f"Start position: {sim.drone.position}")
    print(f"Target 1: {waypoints[0].position}")
    print(f"Target 2: {waypoints[1].position}")
    print()
    
    sim.start_mission(mission)
    
    # Run for limited steps
    for step in range(3000):
        if mission.is_complete:
            print(f"Mission complete at step {step}!")
            break
        
        sim.step()
        
        if step % 300 == 0:
            print(f"Step {step:4d} | Pos: ({sim.drone.position[0]:5.2f}, {sim.drone.position[1]:5.2f}, {sim.drone.position[2]:5.2f}) | Waypoint: {mission.current_waypoint_index}")
    
    print(f"\nFinal position: {sim.drone.position}")
    print(f"Autonomous mode: {sim.autonomous_mode}")
    print(f"Mission complete: {mission.is_complete}")
    print(f"Final waypoint index: {mission.current_waypoint_index}/{len(mission.waypoints)}")
    
    return 0 if mission.is_complete or mission.current_waypoint_index == len(mission.waypoints) else 1


if __name__ == "__main__":
    sys.exit(quick_test())

# Quick test validates navigation to within 0.8m tolerance