"""
Keeps ``robotpy sim`` running at normal speed with REV's simulated motor controllers.

REVLib 2027.0.0 beta 1 has a bug: its simulated SPARK MAXes only run when
simulated time is stepped by hand, as tests do. While time goes by on its
own, their timer is set about 1000 times too far ahead, and no motor ever
turns. So this pauses simulated time and steps it along with the real clock.

``tests/test_real_time.py`` fails once REV has fixed it. Then delete this file,
that test, and the one line in ``robot.py`` that uses them.

The sim window sees that time is paused, and then it stops telling the robot
when you change the mode, enable it or press a button. So this does that too,
as often as the window would.
"""

import threading
import time

from wpilib.simulation import DriverStationSim, is_timing_paused, pause_timing, step_timing

STEP_S = 0.004
"""How far each step goes, seconds: well under the robot's 20 ms loop."""

NEW_DATA_S = 0.02
"""How often to tell the robot about the mode and buttons picked in the sim window, seconds."""

MAX_BEHIND_S = 0.1
"""If the computer can't keep up by more than this, seconds, simulated time runs slower instead."""


def follow_the_real_clock() -> None:
    """Start stepping simulated time from a thread. Does nothing in a test that steps it already."""
    if is_timing_paused():
        return
    pause_timing()
    threading.Thread(target=_run, name="sim time", daemon=True).start()


def _run() -> None:
    done = time.monotonic()
    told = done
    while True:
        behind = time.monotonic() - done
        if behind < STEP_S:
            time.sleep(STEP_S - behind)
            continue
        if behind > MAX_BEHIND_S:
            done += behind - MAX_BEHIND_S
        # Only while a driver station is there, as telling the robot also connects one.
        if time.monotonic() - told >= NEW_DATA_S and DriverStationSim.get_ds_attached():
            told = time.monotonic()
            DriverStationSim.notify_new_data()
        step_timing(STEP_S)
        done += STEP_S
