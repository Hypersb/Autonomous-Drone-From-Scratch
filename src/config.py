from dataclasses import dataclass

WORLD_BOUNDS = (50.0, 50.0, 15.0)
GRAVITY = 9.81
DRONE_MASS = 1.15
MAX_THRUST = 28.0
MAX_ROTATION_RATE = 1.8
DRAG_COEFFICIENT = 0.18
CONTROL_RATE = 4.0
SIMULATION_DT = 1.0 / 60.0


@dataclass(frozen=True)
class DronePhysicsConfig:
    mass: float = DRONE_MASS
    max_thrust: float = MAX_THRUST
    max_rotation_rate: float = MAX_ROTATION_RATE
    gravity: float = GRAVITY
    drag_coefficient: float = DRAG_COEFFICIENT
    control_rate: float = CONTROL_RATE
    dt: float = SIMULATION_DT

# Configuration profiles for different drone types and environments
CONFIG_PROFILES = {'aggressive': {}, 'conservative': {}}