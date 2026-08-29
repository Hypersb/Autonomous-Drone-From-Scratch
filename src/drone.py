from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Tuple

import numpy as np

from .config import DRONE_MASS, DRAG_COEFFICIENT, GRAVITY, MAX_ROTATION_RATE, MAX_THRUST
from .physics import clamp, rotation_matrix_from_rpy


@dataclass
class Drone:
    position: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 3.0], dtype=float))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))
    rpy: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))
    angular_velocity: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))
    radius: float = 0.55
    mass: float = DRONE_MASS
    max_thrust: float = MAX_THRUST
    max_rotation_rate: float = MAX_ROTATION_RATE
    gravity: float = GRAVITY
    drag_coefficient: float = DRAG_COEFFICIENT
    thrust: float = 0.0

    def set_initial_state(self, position: np.ndarray | None = None) -> None:
        if position is not None:
            self.position = np.asarray(position, dtype=float).copy()
        self.velocity = np.zeros(3, dtype=float)
        self.rpy = np.zeros(3, dtype=float)
        self.angular_velocity = np.zeros(3, dtype=float)
        self.thrust = 0.0

    def step(self, dt: float, controls: Tuple[float, float, float, float]) -> None:
        """Advance the drone state by one timestep.

        The four controls represent desired roll, pitch, yaw, and thrust. Roll, pitch,
        and yaw are treated as desired body rates that smoothly converge to the target.
        The thrust produces a force in the body z-direction which is then rotated into
        world coordinates before integration.
        """
        roll_cmd, pitch_cmd, yaw_cmd, thrust_cmd = controls
        roll_cmd = clamp(float(roll_cmd), -1.0, 1.0)
        pitch_cmd = clamp(float(pitch_cmd), -1.0, 1.0)
        yaw_cmd = clamp(float(yaw_cmd), -1.0, 1.0)
        thrust_cmd = clamp(float(thrust_cmd), 0.0, 1.0)

        desired_rates = np.array([roll_cmd, pitch_cmd, yaw_cmd], dtype=float) * self.max_rotation_rate
        smoothing = min(1.0, dt * 6.0)
        self.angular_velocity = (1.0 - smoothing) * self.angular_velocity + smoothing * desired_rates

        self.rpy += self.angular_velocity * dt
        self.rpy[0] = clamp(float(self.rpy[0]), -math.pi / 2.0, math.pi / 2.0)
        self.rpy[1] = clamp(float(self.rpy[1]), -math.pi / 2.0, math.pi / 2.0)

        rotation = rotation_matrix_from_rpy(self.rpy[0], self.rpy[1], self.rpy[2])
        body_up = np.array([0.0, 0.0, 1.0], dtype=float)
        thrust_force = rotation @ body_up * (thrust_cmd * self.max_thrust)

        acceleration = np.array([0.0, 0.0, -self.gravity], dtype=float)
        acceleration += thrust_force / self.mass

        damping = 1.0 - min(0.9, self.drag_coefficient * dt)
        self.velocity = self.velocity * damping + acceleration * dt
        self.position = self.position + self.velocity * dt
        self.thrust = float(thrust_cmd)


def default_controls() -> Tuple[float, float, float, float]:
    return (0.0, 0.0, 0.0, 0.5)

# Drone supports future extensions for propeller dynamics modeling