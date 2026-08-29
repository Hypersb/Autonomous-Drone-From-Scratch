"""Real-time visualization of drone flight in 3D."""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from .environment import Environment
    from .simulation import DroneSimulation


class FlightVisualizer:
    """Visualize drone flight using matplotlib in 3D."""

    def __init__(self, sim: DroneSimulation | None = None, max_history: int = 200):
        """Initialize the visualizer.

        Args:
            sim: DroneSimulation instance to visualize
            max_history: Maximum number of position history points to display
        """
        self.sim = sim
        self.max_history = max_history
        self.position_history: list[np.ndarray] = []
        self._matplotlib_available = False

        try:
            import matplotlib.pyplot as plt
            from mpl_toolkits.mplot3d import Axes3D

            self.plt = plt
            self.Axes3D = Axes3D
            self._matplotlib_available = True
        except ImportError:
            self.plt = None
            self.Axes3D = None

    def update(self, sim: DroneSimulation | None = None) -> None:
        """Update visualization with current drone state.

        Args:
            sim: DroneSimulation instance (uses self.sim if not provided)
        """
        if sim is not None:
            self.sim = sim

        if self.sim is None:
            return

        position = self.sim.drone.position.copy()
        self.position_history.append(position)

        if len(self.position_history) > self.max_history:
            self.position_history.pop(0)

    def render_static(self, title: str = "Drone Flight Path") -> None:
        """Render a static visualization of the recorded flight path.

        Args:
            title: Title for the plot
        """
        if not self._matplotlib_available:
            print("Matplotlib not available for visualization")
            return

        if not self.position_history:
            print("No flight history to display")
            return

        fig = self.plt.figure(figsize=(10, 8))
        ax = fig.add_subplot(111, projection="3d")

        positions = np.array(self.position_history)
        ax.plot(positions[:, 0], positions[:, 1], positions[:, 2], "b-", linewidth=2, label="Flight path")
        ax.scatter(positions[0, 0], positions[0, 1], positions[0, 2], c="g", s=100, label="Start")
        ax.scatter(positions[-1, 0], positions[-1, 1], positions[-1, 2], c="r", s=100, label="End")

        if self.sim and self.sim.environment:
            self._add_environment_to_plot(ax, self.sim.environment)

        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_zlabel("Z (m)")
        ax.set_title(title)
        ax.legend()
        self.plt.show()

    def _add_environment_to_plot(self, ax, environment: Environment) -> None:
        """Add environment bounds and obstacles to the plot.

        Args:
            ax: Matplotlib 3D axes
            environment: Environment object with bounds and obstacles
        """
        bounds = environment.bounds
        half_x, half_y, half_z = bounds

        # Draw world bounds as wireframe box
        from itertools import product

        vertices = np.array(
            list(product([-half_x, half_x], [-half_y, half_y], [0, half_z]))
        )

        # Draw ground plane
        ground = np.array(
            [
                [-half_x, -half_y, 0],
                [half_x, -half_y, 0],
                [half_x, half_y, 0],
                [-half_x, half_y, 0],
                [-half_x, -half_y, 0],
            ]
        )
        ax.plot(ground[:, 0], ground[:, 1], ground[:, 2], "k-", linewidth=1, alpha=0.3)

        # Draw obstacles
        for obstacle in environment.obstacles:
            self._draw_obstacle(ax, obstacle)

    def _draw_obstacle(self, ax, obstacle) -> None:
        """Draw a single obstacle as a wireframe box.

        Args:
            ax: Matplotlib 3D axes
            obstacle: Obstacle object
        """
        center = np.array(obstacle.center)
        size = np.array(obstacle.size)
        half_size = size / 2.0

        # Create vertices of the box
        vertices = np.array(
            [
                center + [-half_size[0], -half_size[1], -half_size[2]],
                center + [half_size[0], -half_size[1], -half_size[2]],
                center + [half_size[0], half_size[1], -half_size[2]],
                center + [-half_size[0], half_size[1], -half_size[2]],
                center + [-half_size[0], -half_size[1], half_size[2]],
                center + [half_size[0], -half_size[1], half_size[2]],
                center + [half_size[0], half_size[1], half_size[2]],
                center + [-half_size[0], half_size[1], half_size[2]],
            ]
        )

        # Draw edges
        edges = [
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 0),
            (4, 5),
            (5, 6),
            (6, 7),
            (7, 4),
            (0, 4),
            (1, 5),
            (2, 6),
            (3, 7),
        ]

        for start, end in edges:
            ax.plot(
                [vertices[start, 0], vertices[end, 0]],
                [vertices[start, 1], vertices[end, 1]],
                [vertices[start, 2], vertices[end, 2]],
                "r-",
                linewidth=1,
                alpha=0.6,
            )

    def get_status_string(self) -> str:
        """Get a formatted string with current flight status."""
        if self.sim is None:
            return "No simulation loaded"

        drone = self.sim.drone
        pos = drone.position
        vel = drone.velocity
        rpy = drone.rpy

        return (
            f"Pos: ({pos[0]:6.2f}, {pos[1]:6.2f}, {pos[2]:6.2f}) m | "
            f"Vel: ({vel[0]:6.2f}, {vel[1]:6.2f}, {vel[2]:6.2f}) m/s | "
            f"Att: ({rpy[0]:5.2f}, {rpy[1]:5.2f}, {rpy[2]:5.2f}) rad | "
            f"Thrust: {drone.thrust:.2f}"
        )

# Visualization supports export to video via matplotlib animation