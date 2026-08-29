"""Navigation and path planning for autonomous drone control."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .physics import clamp


@dataclass
class Waypoint:
    """A single waypoint in a flight path."""

    position: np.ndarray  # [x, y, z]
    yaw: float = 0.0  # desired heading at this waypoint
    hold_time: float = 0.0  # seconds to hold position

    def __post_init__(self):
        self.position = np.asarray(self.position, dtype=float)


@dataclass
class Navigator:
    """Autonomous navigation system for waypoint-based flight."""

    desired_position: np.ndarray = None
    desired_yaw: float = 0.0
    max_horizontal_speed: float = 3.0  # m/s - reduced for stability
    max_vertical_speed: float = 2.0  # m/s - reduced for stability
    waypoint_tolerance: float = 0.5  # meters
    heading_tolerance: float = 0.2  # radians

    def __post_init__(self):
        if self.desired_position is None:
            self.desired_position = np.array([0.0, 0.0, 3.0], dtype=float)

    def set_target(self, target_position: np.ndarray, desired_yaw: float = 0.0) -> None:
        """Set a target position and heading for the drone to navigate to.

        Args:
            target_position: Target [x, y, z] position
            desired_yaw: Target heading in radians
        """
        self.desired_position = np.asarray(target_position, dtype=float)
        self.desired_yaw = desired_yaw

    def compute_desired_attitude(
        self, current_position: np.ndarray, current_yaw: float
    ) -> tuple[float, float, float, float]:
        """Compute desired attitude angles and altitude from current and target positions.

        Args:
            current_position: Current drone position [x, y, z]
            current_yaw: Current drone heading

        Returns:
            (desired_roll, desired_pitch, desired_yaw, desired_altitude)
            Roll and pitch are in radians, normalized to reasonable values
        """
        # Calculate position error
        error = self.desired_position - current_position
        horizontal_error = np.linalg.norm(error[:2])
        
        # Desired altitude
        desired_altitude = self.desired_position[2]

        # Limit speeds to compute desired attitude
        max_roll_pitch = math.atan2(self.max_horizontal_speed, 15.0)  # Increased denominator for safer angles

        if horizontal_error > 0.2:
            # Compute desired velocity direction (normalized)
            horizontal_direction = error[:2] / horizontal_error
            desired_horizontal_speed = min(self.max_horizontal_speed, horizontal_error * 0.5)  # Reduced proportional gain
            desired_vx = horizontal_direction[0] * desired_horizontal_speed
            desired_vy = horizontal_direction[1] * desired_horizontal_speed

            # Convert velocity to attitude (simplified: small angle approximation)
            # For small angles: sin(angle) ≈ angle, tan(angle) ≈ angle
            desired_pitch = clamp(desired_vx / 15.0, -max_roll_pitch, max_roll_pitch)
            desired_roll = clamp(-desired_vy / 15.0, -max_roll_pitch, max_roll_pitch)
        else:
            desired_roll = 0.0
            desired_pitch = 0.0

        # Desired yaw
        desired_yaw = self.desired_yaw

        return desired_roll, desired_pitch, desired_yaw, desired_altitude

    def is_at_target(self, current_position: np.ndarray, current_yaw: float) -> bool:
        """Check if drone has reached the target waypoint.

        Args:
            current_position: Current drone position
            current_yaw: Current drone heading

        Returns:
            True if within tolerance of target
        """
        position_error = np.linalg.norm(self.desired_position - current_position)
        yaw_error = abs(self.desired_yaw - current_yaw)
        yaw_error = min(yaw_error, 2 * math.pi - yaw_error)  # Account for 2π wraparound

        return position_error <= self.waypoint_tolerance and yaw_error <= self.heading_tolerance


@dataclass
class WaypointMission:
    """A sequence of waypoints defining an autonomous mission."""

    waypoints: list[Waypoint]
    current_waypoint_index: int = 0
    hold_start_time: float = 0.0
    is_complete: bool = False

    def get_current_waypoint(self) -> Waypoint | None:
        """Get the current waypoint, or None if mission complete."""
        if self.current_waypoint_index >= len(self.waypoints):
            self.is_complete = True
            return None
        return self.waypoints[self.current_waypoint_index]

    def advance_waypoint(self, current_time: float) -> None:
        """Move to the next waypoint if hold time is satisfied."""
        current_wp = self.get_current_waypoint()
        if current_wp is None:
            return

        time_at_waypoint = current_time - self.hold_start_time
        if time_at_waypoint >= current_wp.hold_time:
            self.current_waypoint_index += 1
            self.hold_start_time = current_time

    def reset(self) -> None:
        """Reset mission to start."""
        self.current_waypoint_index = 0
        self.hold_start_time = 0.0
        self.is_complete = False

# Navigation module: Converts position errors to attitude commands
# Navigator ready for extension with obstacle avoidance algorithms