"""The standard robot tests, plus checks of the scripted values."""

import math

from wpilib.testing.robot_tests import *  # noqa: F401,F403

from dashboard_test_topics import CENTER, ORBIT_RADIUS_M, DashboardTestTopics, pack_mode, unpack_mode


def test_mode_round_trips():
    assert unpack_mode(pack_mode(2, -1, 1.5)) == (2, -1, 1.5)


def test_orbit_stays_on_its_circle():
    for angle in (0.0, 1.0, 2.5):
        pose = DashboardTestTopics._orbit_pose(angle)
        assert math.isclose(math.hypot(pose.x - CENTER.x, pose.y - CENTER.y), ORBIT_RADIUS_M)


def test_battery_sags_under_load():
    assert DashboardTestTopics._battery_volts(1.0) < DashboardTestTopics._battery_volts(5.0)
