"""
Robot health telemetry, split into small independent blocks.

Each block reads one kind of status and logs it to its own telemetry table
(``/Telemetry/Health/<Block>/...``):

- :class:`PowerBlock`: battery, brownout, input voltage and the PDP.
- :class:`ControllerBlock`: the SystemCore itself: CPU temperature, CAN bus
  status, comms and the 3.3 V rail.
- :class:`DriverStationBlock`: alliance, station, mode and match info.
- :class:`SystemBlock`: Linux CPU load, memory and network use (skipped in sim).

:class:`RobotHealth` owns them, runs them every ``Health/updateRateSec``
seconds and is the only part the robot code uses. A block can be used or
deleted on its own: it has one method, ``update()``.

Example:
    >>> from subsystem.health import RobotHealth
    >>> health = RobotHealth()  # doctest: +SKIP  (needs the robot's telemetry set up)
"""

from subsystem.health.controller import ControllerBlock
from subsystem.health.driver_station import DriverStationBlock
from subsystem.health.power import PowerBlock
from subsystem.health.robot_health import RobotHealth
from subsystem.health.system import SystemBlock

__all__ = ["ControllerBlock", "DriverStationBlock", "PowerBlock", "RobotHealth", "SystemBlock"]
