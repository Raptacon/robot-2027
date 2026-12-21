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


# Tests written by Claude.


def test_the_field_file_has_every_tag_in_the_centered_frame():
    tags = {tag_id: (x, y, yaw) for tag_id, x, y, yaw in DashboardTestTopics._load_tags()}
    assert sorted(tags) == list(range(1, 33))
    # Tag 1 is on the red half (negative x in WPILib 2027's frame), near the field's right side.
    x, y, _yaw = tags[1]
    assert math.isclose(x, -3.607, abs_tol=0.01)
    assert math.isclose(y, -3.390, abs_tol=0.01)
    # Every tag is on the field: within half its length and width of the center.
    assert all(abs(x) < 8.4 and abs(y) < 4.1 for x, y, _ in tags.values())


def test_the_cameras_see_tags_somewhere_on_the_orbit():
    topics = object.__new__(DashboardTestTopics)  # only the tags are needed, not the publishers
    topics.tags = DashboardTestTopics._load_tags()
    seen = set()
    for step in range(72):
        seen.update(topics._seen_tags(DashboardTestTopics._orbit_pose(step * math.tau / 72)))
    assert len(seen) >= 4


def test_the_orbit_goes_round_the_field_center():
    assert (CENTER.x, CENTER.y) == (0.0, 0.0)
