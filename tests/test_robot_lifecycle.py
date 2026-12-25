"""
Checks that WPILib really calls the robot's mode methods.

Tests written by Claude. WPILib renames these between releases (``utility_exit``
became ``utility_end`` in the 2027 beta), and a method with an old name is
never called, with no error.
"""

import commands2
import wpilib.simulation
from hal import RobotMode
from wpilib.simulation import DriverStationSim

from robot import MyRobot

MODES = ("robot_", "disabled_", "autonomous_", "teleop_", "utility_", "simulation_")


def test_every_mode_method_is_one_wpilib_calls():
    ours = [name for name in vars(MyRobot) if name.startswith(MODES)]
    assert "utility_end" in ours
    assert [name for name in ours if not hasattr(commands2.TimedCommandRobot, name)] == []


def test_leaving_utility_mode_stops_the_test(control, robot):
    stopped = []
    robot.characterization.stop = lambda: stopped.append(True)
    with control.run_robot():
        control.step_timing(seconds=0.2, autonomous=False, enabled=False)
        DriverStationSim.set_robot_mode(RobotMode.UTILITY)
        DriverStationSim.set_enabled(True)
        DriverStationSim.notify_new_data()
        wpilib.simulation.step_timing(0.1)
        assert not stopped
        DriverStationSim.set_enabled(False)
        DriverStationSim.notify_new_data()
        wpilib.simulation.step_timing(0.1)
        assert stopped
