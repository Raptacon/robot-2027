"""
Tells us when REV's simulator works without our help (see ``sim/real_time.py``), and checks
that the sim window's mode and buttons reach the robot until then.

Tests written by Claude.
"""

import subprocess
import sys

import pytest

SCRIPT = """
import time, hal, rev, wpilib
from wpilib.simulation import DriverStationSim
hal.initialize()
spark = rev.SparkMax(wpilib.CANPort.CAN_D0, 15, rev.SparkMax.MotorType.BRUSHLESS)
DriverStationSim.set_enabled(True)
for _ in range(50):
    DriverStationSim.notify_new_data()
    spark.set_voltage(6.0)
    time.sleep(0.02)
print("output", spark.get_applied_output().get())
"""


@pytest.mark.xfail(strict=True, reason="REVLib 2027 beta 1 bug. If this passes, REV fixed it: delete sim/real_time.py")
def test_revs_simulator_runs_in_real_time():
    # A program of its own, as the other tests pause simulated time.
    result = subprocess.run([sys.executable, "-c", SCRIPT], capture_output=True, text=True, timeout=60)
    if result.returncode != 0:
        pytest.exit(f"The check itself failed: {result.stderr[-500:]}", returncode=1)
    assert float(result.stdout.split("output")[-1]) > 0.4


# The sim window sets the mode and buttons, but doesn't tell the robot while simulated time is paused.
WINDOW_SCRIPT = """
import os, threading, time, hal, wpilib
from wpilib.simulation import DriverStationSim, XboxControllerSim
from sim.real_time import follow_the_real_clock

class Robot(wpilib.TimedRobot):
    def __init__(self):
        super().__init__()
        self.stick = wpilib.XboxController(0)

    def simulation_start(self):
        follow_the_real_clock()
        threading.Thread(target=window, args=(self,), daemon=True).start()

def show(name, robot):
    time.sleep(0.5)
    state = wpilib.RobotState
    print(name, state.is_ds_attached(), state.is_utility(), state.is_enabled(), robot.stick.get_a_button(), flush=True)

def window(robot):
    show("start", robot)
    DriverStationSim.set_ds_attached(True)
    DriverStationSim.set_robot_mode(hal.RobotMode.UTILITY)
    show("utility", robot)
    DriverStationSim.set_enabled(True)
    stick = XboxControllerSim(0)
    stick.set_axes_available(6)
    stick.set_axes_maximum_index(5)
    stick.set_buttons_available(15)
    stick.set_buttons_maximum_index(14)
    stick.set_a_button(True)
    show("enabled", robot)
    os._exit(0)

hal.initialize()
Robot().start_competition()
"""


def test_what_is_picked_in_the_sim_window_reaches_the_robot():
    result = subprocess.run([sys.executable, "-c", WINDOW_SCRIPT], capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stderr[-1000:]
    # Driver station there, Utility, enabled, A held.
    assert "start False False False False" in result.stdout, "nobody picked a mode yet"
    assert "utility True True False False" in result.stdout
    assert "enabled True True True True" in result.stdout
