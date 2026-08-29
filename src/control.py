"""PID-based attitude and altitude controllers for autonomous flight."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .physics import clamp


@dataclass
class PIDController:
    """Simple PID controller for single-axis control."""

    kp: float = 1.0
    ki: float = 0.0
    kd: float = 0.1
    integral: float = 0.0
    last_error: float = 0.0
    integral_max: float = 10.0

    def update(self, error: float, dt: float) -> float:
        """Calculate PID output given the current error."""
        self.integral += error * dt
        self.integral = clamp(self.integral, -self.integral_max, self.integral_max)
        derivative = (error - self.last_error) / dt if dt > 0 else 0.0
        self.last_error = error

        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        return output

    def reset(self) -> None:
        """Reset the controller state."""
        self.integral = 0.0
        self.last_error = 0.0


@dataclass
class AttitudeController:
    """Controller for drone attitude (roll, pitch, yaw) and altitude."""

    roll_controller: PIDController = None
    pitch_controller: PIDController = None
    yaw_controller: PIDController = None
    altitude_controller: PIDController = None

    def __post_init__(self) -> None:
        if self.roll_controller is None:
            self.roll_controller = PIDController(kp=0.8, kd=0.4)
        if self.pitch_controller is None:
            self.pitch_controller = PIDController(kp=0.8, kd=0.4)
        if self.yaw_controller is None:
            self.yaw_controller = PIDController(kp=0.8, kd=0.25)
        if self.altitude_controller is None:
            self.altitude_controller = PIDController(kp=1.8, ki=0.2, kd=0.9)

    def compute_attitude_controls(
        self, desired_roll: float, desired_pitch: float, desired_yaw: float, current_rpy: np.ndarray, dt: float
    ) -> tuple[float, float, float]:
        """Compute roll, pitch, yaw control outputs.

        Args:
            desired_roll: Target roll angle in radians
            desired_pitch: Target pitch angle in radians
            desired_yaw: Target yaw angle in radians
            current_rpy: Current (roll, pitch, yaw) angles in radians
            dt: Timestep

        Returns:
            (roll_cmd, pitch_cmd, yaw_cmd) normalized to [-1, 1]
        """
        roll_cmd = self.roll_controller.update(desired_roll - current_rpy[0], dt)
        pitch_cmd = self.pitch_controller.update(desired_pitch - current_rpy[1], dt)
        yaw_error = desired_yaw - current_rpy[2]
        # Normalize yaw error to [-pi, pi]
        yaw_error = math.atan2(math.sin(yaw_error), math.cos(yaw_error))
        yaw_cmd = self.yaw_controller.update(yaw_error, dt)

        roll_cmd = clamp(roll_cmd, -1.0, 1.0)
        pitch_cmd = clamp(pitch_cmd, -1.0, 1.0)
        yaw_cmd = clamp(yaw_cmd, -1.0, 1.0)

        return roll_cmd, pitch_cmd, yaw_cmd

    def compute_altitude_control(self, desired_z: float, current_z: float, current_vz: float, dt: float) -> float:
        """Compute thrust control output for altitude hold.

        Args:
            desired_z: Target altitude
            current_z: Current altitude (z-position)
            current_vz: Current vertical velocity
            dt: Timestep

        Returns:
            thrust_cmd normalized to [0, 1]
        """
        altitude_error = desired_z - current_z
        thrust_cmd = 0.5 + self.altitude_controller.update(altitude_error, dt)
        thrust_cmd = clamp(thrust_cmd, 0.0, 1.0)
        return thrust_cmd

    def reset(self) -> None:
        """Reset all controller states."""
        self.roll_controller.reset()
        self.pitch_controller.reset()
        self.yaw_controller.reset()
        self.altitude_controller.reset()

# Additional documentation: PID controller gains tuned for stable autonomous flight
# Optimization: Conservative tuning for stability across wide range of conditions
# Use Ziegler-Nichols method for tuning gains in custom scenarios