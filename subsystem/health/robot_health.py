"""The subsystem the robot owns: runs the health blocks at a slow, adjustable rate."""

from collections.abc import Sequence

import commands2
import tunables
import wpilib

from subsystem.health.controller import ControllerBlock
from subsystem.health.driver_station import DriverStationBlock
from subsystem.health.power import PowerBlock
from subsystem.health.system import SystemBlock


class RobotHealth(commands2.Subsystem):
    """Logs battery, controller, Driver Station and (on the robot) Linux health data.

    The tunable ``Health/updateRateSec`` sets how often the blocks run
    (0 = every loop). The default 0.5 s keeps the many reads, and the
    ``/proc`` file reads, out of most loops: health values don't need to be
    faster than that.

    Args:
        update_rate_s: The starting value of ``Health/updateRateSec``.
        can_buses: The CAN buses to log status for (see :class:`ControllerBlock`).

    Attributes:
        blocks: The blocks it runs, in order. Add or remove one to change
            what is logged.
    """

    def __init__(
        self, update_rate_s: float = 0.5, can_buses: Sequence[wpilib.CANPort] = (wpilib.CANPort.CAN_D0,)
    ) -> None:
        super().__init__()
        self._rate = tunables.add_double("Health/updateRateSec", update_rate_s)
        self._last_update = 0.0
        self.blocks: list = [PowerBlock(), ControllerBlock(can_buses), DriverStationBlock()]
        # Linux metrics only exist on the robot
        if not wpilib.RobotBase.is_simulation():
            self.blocks.append(SystemBlock())

    def periodic(self) -> None:
        now = wpilib.Timer.get_timestamp()
        rate = self._rate.get()
        if rate > 0.0 and (now - self._last_update) < rate:
            return
        self._last_update = now
        for block in self.blocks:
            block.update()
