"""
The wheel radius test's own dashboard page, on the whole simulated robot.

Tests written by Claude. The page should come and go with the test picked on
the Characterization chooser, and every topic it names should be on the robot.
"""

import doctest
import importlib

import hal
import ntcore
import pytest
from wpilib.simulation import DriverStationSim, XboxControllerSim

from commands.drive.wheel_radius_page import RESULTS, wheel_radius_page
from config.robots.swerve_test_bot import CONFIG
from tests.test_test_mode import connect, enable_test_mode, hold_a, pick_on_dashboard, step

PAGE = "/raptaboard/Pages/wheel-radius"


@pytest.fixture
def network():
    """The robot's NetworkTables, with every topic subscribed to."""
    instance = ntcore.NetworkTableInstance.get_default()
    everything = ntcore.MultiSubscriber(instance, ["/"])
    yield instance
    everything.close()


def names(network):
    return {topic.get_name() for topic in network.get_topics() if topic.exists()}


def test_examples_in_docstrings():
    result = doctest.testmod(importlib.import_module("commands.drive.wheel_radius_page"))
    assert result.attempted > 0
    assert result.failed == 0


def test_the_page_comes_and_goes_with_the_test(control, robot, network):
    connect(XboxControllerSim(0))
    picked = pick_on_dashboard("Wheel radius")
    with control.run_robot():
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert PAGE not in names(network), "picked, but not in Utility mode"
        DriverStationSim.set_robot_mode(hal.RobotMode.UTILITY)
        step(0.2)
        assert PAGE in names(network), "before enabling, to read what to do"
        assert network.get_entry("/Elastic/SelectedTab").get_string("") == PAGE, "raptaboard opens it"
        picked.set("Steer step test")
        step(0.2)
        assert PAGE not in names(network), "another test is picked"
        picked.set("Wheel radius")
        step(0.2)
        assert PAGE in names(network)
        DriverStationSim.set_robot_mode(hal.RobotMode.TELEOPERATED)
        step(0.2)
        assert PAGE not in names(network), "Utility mode ended"
    picked.close()


def test_every_topic_is_on_the_robot_and_the_result_stays(control, robot, network):
    stick = connect(XboxControllerSim(0))
    picked = pick_on_dashboard("Wheel radius")
    with control.run_robot():
        enable_test_mode(control)
        assert network.get_entry(f"{RESULTS}/status").get_string("") == "Ready"
        hold_a(stick, True)
        step(2.0)
        assert network.get_entry(f"{RESULTS}/status").get_string("") == "Getting up to speed"
        step(13.0)
        assert network.get_entry(f"{RESULTS}/status").get_string("") == "Measuring"
        assert network.get_entry(f"{RESULTS}/turned_deg").get_double(0) > 90
        for corner in robot.drivetrain.config.corners:
            radius_m = network.get_entry(f"{RESULTS}/wheels_m/{corner.name}").get_double(0)
            assert radius_m == pytest.approx(CONFIG.wheel_radius_m, rel=0.02)
        hold_a(stick, False)
        step(0.5)
        assert network.get_entry(f"{RESULTS}/status").get_string("").startswith("Done")
        page = wheel_radius_page([corner.name for corner in robot.drivetrain.config.corners])
        wanted = {w.settings["topic"] for w, _ in page.placed if "topic" in w.settings}
        assert wanted - names(network) == set()
        assert PAGE in names(network), "the test is over, and its result can still be read"
    picked.close()


def test_the_dial_turns_as_the_robot_does_and_a_full_turn_still_reads_360():
    showing = [
        w for w, _ in wheel_radius_page(["frontLeft"]).placed if w.settings.get("topic") == f"{RESULTS}/turned_deg"
    ]
    dial, turned = sorted(showing, key=lambda w: w.kind)
    assert dial.kind == "Gyro"
    assert dial.settings["counter_clockwise_positive"], "the test spins the robot counterclockwise"
    assert turned.kind == "Text Display", "the dial reads 0 again after a full turn"
