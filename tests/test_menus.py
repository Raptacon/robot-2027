"""
This robot's own menus at the top of raptaboard.

Tests written by Claude.
"""

import json

import hal
import ntcore
import wpilib
from wpilib.simulation import DriverStationSim

BAR = "/raptaboard/Menus/"


def test_the_robots_own_menus_come_and_go(control, robot):
    """Which code it has while disabled, and the tests to run in Utility mode."""
    network = ntcore.NetworkTableInstance.get_default()
    everything = ntcore.MultiSubscriber(network, ["/"])

    def there() -> set[str]:
        return {t.get_name().removeprefix(BAR) for t in network.get_topics() if t.get_name().startswith(BAR)}

    with control.run_robot():
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert there() == {"code"}
        assert network.get_entry("/Telemetry/Code/version").get_string("") != ""
        DriverStationSim.set_robot_mode(hal.RobotMode.UTILITY)
        DriverStationSim.notify_new_data()
        wpilib.simulation.step_timing(0.2)
        assert there() == {"code", "test-to-run"}
        tests = json.loads(network.get_entry(f"{BAR}test-to-run").get_string(""))
        names = {topic.get_name() for topic in network.get_topics()}
        assert f"{tests['topic']}/options" in names, "its chooser is on the robot"
        assert "/Telemetry/Health/DriverStation/mode" in names, "for the Characterization page"
        control.step_timing(seconds=0.5, autonomous=False, enabled=True)
        assert there() == set(), "enabled in teleop: neither"
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert there() == {"code"}
    everything.close()
