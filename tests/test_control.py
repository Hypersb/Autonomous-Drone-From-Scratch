"""Tests for control systems."""

import math

import numpy as np

from src.control import AttitudeController, PIDController


def test_pid_controller_basic():
    """Test basic PID controller operation."""
    controller = PIDController(kp=1.0, ki=0.0, kd=0.0)
    
    # Should output proportional to error
    output = controller.update(1.0, 0.01)
    assert output == 1.0
    
    # Reset and test with negative error
    controller.reset()
    output = controller.update(-1.0, 0.01)
    assert output == -1.0


def test_pid_controller_integral():
    """Test PID integral term accumulation."""
    controller = PIDController(kp=0.0, ki=1.0, kd=0.0)
    
    # Integrate error over time
    output1 = controller.update(1.0, 0.1)
    output2 = controller.update(1.0, 0.1)
    
    # Integral should accumulate
    assert output2 > output1


def test_pid_controller_integral_clamping():
    """Test that integral term is clamped."""
    controller = PIDController(kp=0.0, ki=1.0, kd=0.0, integral_max=5.0)
    
    # Apply large error many times
    for _ in range(100):
        controller.update(10.0, 0.1)
    
    # Integral should not exceed max
    assert abs(controller.integral) <= 5.0


def test_attitude_controller_initialization():
    """Test attitude controller initializes with default PID values."""
    controller = AttitudeController()
    
    assert controller.roll_controller is not None
    assert controller.pitch_controller is not None
    assert controller.yaw_controller is not None
    assert controller.altitude_controller is not None


def test_attitude_controller_computes_attitude():
    """Test attitude controller computes reasonable attitude commands."""
    controller = AttitudeController()
    
    current_rpy = np.array([0.0, 0.0, 0.0], dtype=float)
    desired_roll = 0.1
    desired_pitch = 0.1
    desired_yaw = 0.0
    dt = 0.016
    
    roll_cmd, pitch_cmd, yaw_cmd = controller.compute_attitude_controls(
        desired_roll, desired_pitch, desired_yaw, current_rpy, dt
    )
    
    # Commands should be normalized
    assert -1.0 <= roll_cmd <= 1.0
    assert -1.0 <= pitch_cmd <= 1.0
    assert -1.0 <= yaw_cmd <= 1.0
    
    # Should command in correct direction
    assert roll_cmd > 0.0  # Positive error -> positive command
    assert pitch_cmd > 0.0


def test_attitude_controller_altitude():
    """Test altitude controller computes thrust commands."""
    controller = AttitudeController()
    
    desired_z = 5.0
    current_z = 3.0
    current_vz = 0.0
    dt = 0.016
    
    thrust_cmd = controller.compute_altitude_control(desired_z, current_z, current_vz, dt)
    
    # Thrust should be normalized
    assert 0.0 <= thrust_cmd <= 1.0
    
    # Should command higher thrust when below target
    assert thrust_cmd > 0.5


def test_attitude_controller_reset():
    """Test that reset clears controller state."""
    controller = AttitudeController()
    
    # Apply some updates
    controller.roll_controller.update(1.0, 0.01)
    assert controller.roll_controller.integral != 0.0
    
    # Reset
    controller.reset()
    
    # All controllers should have zero state
    assert controller.roll_controller.integral == 0.0
    assert controller.pitch_controller.integral == 0.0
    assert controller.yaw_controller.integral == 0.0
    assert controller.altitude_controller.integral == 0.0

# Controller stability is verified through tuned PID gains