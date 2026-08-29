import numpy as np

from src.drone import Drone
from src.environment import Environment
from src.simulation import DroneSimulation


def test_drone_simulation_starts_in_a_safe_state():
    sim = DroneSimulation()
    assert sim.drone.position.shape == (3,)
    assert np.allclose(sim.drone.velocity, np.zeros(3))
    assert sim.drone.position[2] > 0.0


def test_simulation_step_moves_drone_when_controls_are_applied():
    sim = DroneSimulation()
    start = sim.drone.position.copy()
    sim.apply_controls((0.0, 0.0, 0.0, 0.8))
    sim.step()
    assert np.linalg.norm(sim.drone.position - start) > 0.0


def test_environment_collision_detects_boundary_violation():
    environment = Environment()
    position = np.array([49.9, 0.0, 1.0], dtype=float)
    assert environment.collides(position, radius=0.55)
