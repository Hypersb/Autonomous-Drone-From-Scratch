import math

from src.physics import clamp, rotation_matrix_from_rpy
from src.environment import Environment


def test_clamp_ranges_values():
    assert clamp(5.0, -2.0, 2.0) == 2.0
    assert clamp(-5.0, -2.0, 2.0) == -2.0
    assert clamp(1.5, -2.0, 2.0) == 1.5


def test_rotation_matrix_is_valid_for_zero_angles():
    matrix = rotation_matrix_from_rpy(0.0, 0.0, 0.0)
    assert matrix.shape == (3, 3)
    assert math.isclose(matrix[0, 0], 1.0, abs_tol=1e-9)
    assert math.isclose(matrix[1, 1], 1.0, abs_tol=1e-9)
    assert math.isclose(matrix[2, 2], 1.0, abs_tol=1e-9)


def test_environment_has_expected_bounds_and_obstacles():
    env = Environment()
    assert env.bounds == (50.0, 50.0, 15.0)
    assert len(env.obstacles) >= 3
    assert env.start_position[2] > 0.0
