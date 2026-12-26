"""
Let the wheels be turned by hand while the robot is disabled, for zeroing them.

The steer motors are normally in brake mode: a stopped motor resists being
turned, so the wheels stay where they are when the robot is pushed. That also
makes them stiff to point forward by hand for
``commands/drive/calibrate_offsets.py``. This command puts the steer motors in
coast mode, so they turn freely, and back in brake mode when it ends.

On the dashboard it's the ``Characterization/Loosen wheels`` switch. It works
only while the robot is disabled: enabling the robot turns it off, and it stays
off until someone turns it on again. It never moves a motor. The drive motors
stay in brake mode, as only the steering has to move.

Example:
    ``toggle("Characterization/Loosen wheels", LoosenWheels(drivetrain))``
"""

import commands2
import wpilib

from subsystem.drivetrain.drivetrain import Drivetrain


class LoosenWheels(commands2.Command):
    """Put the steer motors in coast mode until this ends or the robot is enabled.

    It doesn't take over the drivetrain, as it sends no motor any output.

    Args:
        drivetrain: The drivetrain.
    """

    def __init__(self, drivetrain: Drivetrain) -> None:
        super().__init__()
        self.drivetrain = drivetrain
        self.set_name("Loosen wheels")

    def initialize(self) -> None:
        if wpilib.RobotState.is_disabled():
            self.drivetrain.set_steer_coast(True)

    def is_finished(self) -> bool:
        return not wpilib.RobotState.is_disabled()

    def end(self, interrupted: bool) -> None:
        self.drivetrain.set_steer_coast(False)

    def runs_when_disabled(self) -> bool:
        return True
