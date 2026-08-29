from __future__ import annotations

from dataclasses import dataclass, field
from typing import Tuple

import numpy as np

from .config import SIMULATION_DT
from .control import AttitudeController
from .drone import Drone
from .environment import Environment
from .navigator import Navigator, WaypointMission


@dataclass
class DroneSimulation:
    """Minimal simulation loop for interactive or debug control.

    This class keeps the physics, environment, and control loop separated but easy to
    inspect. It intentionally avoids heavy rendering so it remains useful both for
    manual flight testing and for future headless training runs.
    """

    drone: Drone = field(default_factory=Drone)
    environment: Environment = field(default_factory=Environment)
    dt: float = SIMULATION_DT
    controls: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.5)
    attitude_controller: AttitudeController = field(default_factory=AttitudeController)
    navigator: Navigator = field(default_factory=Navigator)
    mission: WaypointMission | None = None
    mission_start_time: float = 0.0
    simulation_time: float = 0.0
    autonomous_mode: bool = False

    def __post_init__(self) -> None:
        self.drone.set_initial_state(self.environment.start_position.copy())
        self.navigator.set_target(self.environment.start_position)

    def apply_controls(self, controls: Tuple[float, float, float, float]) -> None:
        """Apply manual controls (disables autonomous mode)."""
        self.controls = controls
        self.autonomous_mode = False

    def start_mission(self, mission: WaypointMission) -> None:
        """Start executing an autonomous mission."""
        self.mission = mission
        self.mission.reset()
        self.mission_start_time = self.simulation_time
        self.autonomous_mode = True
        self.attitude_controller.reset()

    def step(self) -> None:
        """Advance simulation by one timestep."""
        self.simulation_time += self.dt

        if self.autonomous_mode and self.mission is not None:
            self._update_autonomous_control()
        
        self.drone.step(self.dt, self.controls)
        
        if self.environment.collides(self.drone.position, radius=self.drone.radius):
            self.drone.velocity *= 0.1
            self.drone.thrust = 0.0
            if self.autonomous_mode:
                self.autonomous_mode = False

    def _update_autonomous_control(self) -> None:
        """Update controls for autonomous mission execution."""
        if self.mission is None:
            return

        current_wp = self.mission.get_current_waypoint()
        if current_wp is None:
            self.autonomous_mode = False
            return

        # Set navigation target
        self.navigator.set_target(current_wp.position, current_wp.yaw)

        # Compute desired attitude from navigation
        desired_roll, desired_pitch, desired_yaw, desired_altitude = self.navigator.compute_desired_attitude(
            self.drone.position, self.drone.rpy[2]
        )

        # Use attitude controller to compute control inputs
        roll_cmd, pitch_cmd, yaw_cmd = self.attitude_controller.compute_attitude_controls(
            desired_roll, desired_pitch, desired_yaw, self.drone.rpy, self.dt
        )

        thrust_cmd = self.attitude_controller.compute_altitude_control(
            desired_altitude, self.drone.position[2], self.drone.velocity[2], self.dt
        )

        self.controls = (roll_cmd, pitch_cmd, yaw_cmd, thrust_cmd)

        # Check if waypoint reached
        if self.navigator.is_at_target(self.drone.position, self.drone.rpy[2]):
            self.mission.advance_waypoint(self.simulation_time - self.mission_start_time)

    def reset(self) -> None:
        self.drone.set_initial_state(self.environment.start_position.copy())
        self.controls = (0.0, 0.0, 0.0, 0.5)
        self.mission = None
        self.simulation_time = 0.0
        self.autonomous_mode = False
        self.attitude_controller.reset()

# Simulation: Unified framework supporting manual and autonomous control modes
# Integration: All modules work together seamlessly in unified simulation
# Vectorized NumPy operations enable efficient batched simulations