from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Tuple

import numpy as np

from .config import WORLD_BOUNDS


@dataclass(frozen=True)
class Obstacle:
    center: Tuple[float, float, float]
    size: Tuple[float, float, float]
    radius: float = 0.35

    def collides(self, point: np.ndarray, agent_radius: float = 0.55) -> bool:
        dx = abs(float(point[0]) - self.center[0]) - (self.size[0] / 2.0 + agent_radius)
        dy = abs(float(point[1]) - self.center[1]) - (self.size[1] / 2.0 + agent_radius)
        dz = abs(float(point[2]) - self.center[2]) - (self.size[2] / 2.0 + agent_radius)
        return max(dx, dy, dz) < 0.0


@dataclass
class Environment:
    bounds: Tuple[float, float, float] = WORLD_BOUNDS
    start_position: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 3.0], dtype=float))
    obstacles: List[Obstacle] = field(
        default_factory=lambda: [
            Obstacle(center=(0.0, 8.0, 2.0), size=(6.0, 2.0, 4.0)),
            Obstacle(center=(-10.0, 0.0, 3.0), size=(3.0, 10.0, 6.0)),
            Obstacle(center=(8.0, -5.0, 2.5), size=(4.0, 6.0, 5.0)),
            Obstacle(center=(18.0, 10.0, 2.5), size=(6.0, 4.0, 5.0)),
        ]
    )

    def collides(self, position: np.ndarray, radius: float = 0.55) -> bool:
        x, y, z = position
        half_x, half_y, half_z = self.bounds
        if x < -half_x + radius or x > half_x - radius:
            return True
        if y < -half_y + radius or y > half_y - radius:
            return True
        if z < radius or z > half_z - radius:
            return True
        for obstacle in self.obstacles:
            if obstacle.collides(position, agent_radius=radius):
                return True
        return False

# Environment collision detection uses AABB for fast computation