"""Telemetry and data logging for drone flights."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np


@dataclass
class FlightFrame:
    """A single frame of telemetry data from a drone flight."""

    time: float
    position: np.ndarray  # [x, y, z]
    velocity: np.ndarray  # [vx, vy, vz]
    rpy: np.ndarray  # [roll, pitch, yaw]
    angular_velocity: np.ndarray  # [roll_rate, pitch_rate, yaw_rate]
    thrust: float
    controls: tuple[float, float, float, float]  # (roll_cmd, pitch_cmd, yaw_cmd, thrust_cmd)
    metadata: dict[str, Any] = field(default_factory=dict)


@dataclass
class FlightLog:
    """A complete log of a drone flight."""

    frames: list[FlightFrame] = field(default_factory=list)
    mission_name: str = "unnamed_flight"

    def add_frame(
        self,
        time: float,
        position: np.ndarray,
        velocity: np.ndarray,
        rpy: np.ndarray,
        angular_velocity: np.ndarray,
        thrust: float,
        controls: tuple[float, float, float, float],
        metadata: dict[str, Any] | None = None,
    ) -> None:
        """Record a single frame of telemetry data."""
        frame = FlightFrame(
            time=time,
            position=np.asarray(position, dtype=float).copy(),
            velocity=np.asarray(velocity, dtype=float).copy(),
            rpy=np.asarray(rpy, dtype=float).copy(),
            angular_velocity=np.asarray(angular_velocity, dtype=float).copy(),
            thrust=thrust,
            controls=controls,
            metadata=metadata or {},
        )
        self.frames.append(frame)

    def get_position_history(self) -> np.ndarray:
        """Get all recorded positions as (n, 3) array."""
        if not self.frames:
            return np.array([], dtype=float).reshape(0, 3)
        return np.array([f.position for f in self.frames], dtype=float)

    def get_velocity_history(self) -> np.ndarray:
        """Get all recorded velocities as (n, 3) array."""
        if not self.frames:
            return np.array([], dtype=float).reshape(0, 3)
        return np.array([f.velocity for f in self.frames], dtype=float)

    def get_time_history(self) -> np.ndarray:
        """Get all recorded times as (n,) array."""
        if not self.frames:
            return np.array([], dtype=float)
        return np.array([f.time for f in self.frames], dtype=float)

    def get_summary(self) -> dict[str, Any]:
        """Get a summary of flight statistics."""
        if not self.frames:
            return {"frames": 0}

        positions = self.get_position_history()
        times = self.get_time_history()

        max_altitude = float(np.max(positions[:, 2]))
        max_distance = float(np.max(np.linalg.norm(positions[:, :2], axis=1)))
        total_time = float(times[-1] - times[0]) if len(times) > 1 else 0.0

        return {
            "mission_name": self.mission_name,
            "frames": len(self.frames),
            "total_time": total_time,
            "max_altitude": max_altitude,
            "max_horizontal_distance": max_distance,
            "start_position": positions[0].tolist() if len(positions) > 0 else None,
            "end_position": positions[-1].tolist() if len(positions) > 0 else None,
        }

    def clear(self) -> None:
        """Clear all recorded frames."""
        self.frames.clear()

# Telemetry: Records complete flight history for post-flight analysis
# Telemetry data can be exported to CSV for analysis in external tools