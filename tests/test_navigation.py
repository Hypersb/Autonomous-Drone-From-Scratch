"""Tests for navigation and waypoint mission systems."""

import math

import numpy as np

from src.navigator import Navigator, Waypoint, WaypointMission


def test_waypoint_creation():
    """Test creating waypoint objects."""
    wp = Waypoint(position=[1.0, 2.0, 3.0], yaw=0.5, hold_time=1.0)
    
    assert np.allclose(wp.position, [1.0, 2.0, 3.0])
    assert wp.yaw == 0.5
    assert wp.hold_time == 1.0


def test_navigator_initialization():
    """Test navigator initializes with default state."""
    nav = Navigator()
    
    assert nav.desired_position is not None
    assert nav.desired_yaw == 0.0
    assert nav.max_horizontal_speed > 0
    assert nav.max_vertical_speed > 0


def test_navigator_set_target():
    """Test setting navigation target."""
    nav = Navigator()
    target = np.array([5.0, 10.0, 3.0], dtype=float)
    
    nav.set_target(target, desired_yaw=1.57)
    
    assert np.allclose(nav.desired_position, target)
    assert nav.desired_yaw == 1.57


def test_navigator_at_target_detection():
    """Test target waypoint detection."""
    nav = Navigator()
    target = np.array([5.0, 0.0, 3.0], dtype=float)
    nav.set_target(target, desired_yaw=0.0)
    
    # Far from target
    current_pos = np.array([0.0, 0.0, 0.0], dtype=float)
    assert not nav.is_at_target(current_pos, 0.0)
    
    # Very close to target
    current_pos = np.array([5.01, 0.01, 3.01], dtype=float)
    assert nav.is_at_target(current_pos, 0.0)


def test_navigator_compute_attitude():
    """Test attitude computation from position error."""
    nav = Navigator()
    target = np.array([5.0, 0.0, 3.0], dtype=float)
    nav.set_target(target)
    
    current_pos = np.array([0.0, 0.0, 3.0], dtype=float)
    current_yaw = 0.0
    
    desired_roll, desired_pitch, desired_yaw, desired_alt = nav.compute_desired_attitude(
        current_pos, current_yaw
    )
    
    # Should have positive pitch to move forward
    assert desired_pitch > 0.0
    # Roll should be near zero (moving in x direction)
    assert abs(desired_roll) < 0.1
    # Altitude should match target
    assert desired_alt == 3.0


def test_navigator_lateral_speed_limiting():
    """Test that horizontal speed is limited."""
    nav = Navigator(max_horizontal_speed=2.0)
    target = np.array([100.0, 0.0, 3.0], dtype=float)
    nav.set_target(target)
    
    current_pos = np.array([0.0, 0.0, 3.0], dtype=float)
    current_yaw = 0.0
    
    desired_roll, desired_pitch, desired_yaw, desired_alt = nav.compute_desired_attitude(
        current_pos, current_yaw
    )
    
    # Pitch should be limited by max speed and gravity
    max_pitch = math.atan2(nav.max_horizontal_speed, 9.81)
    assert abs(desired_pitch) <= max_pitch


def test_waypoint_mission_creation():
    """Test creating a waypoint mission."""
    wps = [
        Waypoint([0.0, 0.0, 3.0], yaw=0.0, hold_time=0.0),
        Waypoint([5.0, 0.0, 3.0], yaw=0.0, hold_time=1.0),
        Waypoint([5.0, 5.0, 5.0], yaw=1.57, hold_time=0.5),
    ]
    
    mission = WaypointMission(wps)
    
    assert len(mission.waypoints) == 3
    assert mission.current_waypoint_index == 0
    assert not mission.is_complete


def test_waypoint_mission_progression():
    """Test mission waypoint progression."""
    wps = [
        Waypoint([0.0, 0.0, 3.0], yaw=0.0, hold_time=0.0),
        Waypoint([5.0, 0.0, 3.0], yaw=0.0, hold_time=0.0),
        Waypoint([5.0, 5.0, 5.0], yaw=1.57, hold_time=0.0),
    ]
    
    mission = WaypointMission(wps)
    
    # Start at first waypoint
    assert mission.get_current_waypoint() == wps[0]
    
    # Advance to next
    mission.advance_waypoint(0.0)
    assert mission.current_waypoint_index == 1
    assert mission.get_current_waypoint() == wps[1]
    
    # Advance to end
    mission.advance_waypoint(0.0)
    assert mission.current_waypoint_index == 2
    assert mission.get_current_waypoint() == wps[2]
    
    # Advance past end
    mission.advance_waypoint(0.0)
    assert mission.get_current_waypoint() is None
    assert mission.is_complete


def test_waypoint_mission_hold_time():
    """Test mission respects hold time at waypoints."""
    wps = [
        Waypoint([0.0, 0.0, 3.0], yaw=0.0, hold_time=2.0),
        Waypoint([5.0, 0.0, 3.0], yaw=0.0, hold_time=0.0),
    ]
    
    mission = WaypointMission(wps)
    mission.hold_start_time = 0.0
    
    # Not enough time
    mission.advance_waypoint(1.0)
    assert mission.current_waypoint_index == 0
    
    # Enough time
    mission.advance_waypoint(2.5)
    assert mission.current_waypoint_index == 1


def test_waypoint_mission_reset():
    """Test mission reset."""
    wps = [
        Waypoint([0.0, 0.0, 3.0]),
        Waypoint([5.0, 0.0, 3.0]),
    ]
    
    mission = WaypointMission(wps)
    mission.current_waypoint_index = 2
    mission.is_complete = True
    
    mission.reset()
    
    assert mission.current_waypoint_index == 0
    assert mission.is_complete == False

# Navigation tests verify waypoint following at various tolerances