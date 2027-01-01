"""
Shows which code the robot has at the top of raptaboard, so before a match you can see that it's the code you think it is.

:mod:`raptaboardlib.code_version` finds the git branch and commit.
"""

import telemetry
import wpilib
from commands2 import InstantCommand
from commands2.button import Trigger

from raptaboardlib import Raptaboard, info
from raptaboardlib.code_version import code_version


def publish_code_version(rb: Raptaboard) -> None:
    """Log the version as ``/Telemetry/Code/version``, and show it at the top of raptaboard while disabled.

    It's on raptaboard's top row, beside the connection, orange if the code had changes that
    weren't committed. Call it once, from ``robot.py``.

    Args:
        rb: The robot's raptaboard.
    """
    version = code_version()
    telemetry.get_table("Code").log("version", version.text if version else "not known")
    changed = version is not None and version.changed
    hint = "The commit this code came from" + (". It had changes that weren't committed" if changed else "")

    def show() -> None:
        rb.menu("Code", info("/Telemetry/Code/version"), row=1, warn=changed, hint=hint)

    disabled = Trigger(wpilib.RobotState.is_disabled)
    disabled.on_true(InstantCommand(show).ignoring_disable(True))
    disabled.on_false(InstantCommand(lambda: rb.remove_menu("Code")).ignoring_disable(True))
    if wpilib.RobotState.is_disabled():
        show()  # a Trigger only acts on a change, and the robot starts disabled
