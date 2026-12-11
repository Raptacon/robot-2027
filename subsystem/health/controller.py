"""The SystemCore itself: identity, temperature, CAN bus status, comms and the 3.3 V rail."""

from collections.abc import Sequence

import telemetry
import wpilib


class ControllerBlock:
    """Logs the robot controller's status to ``Health/Controller``.

    Values: ``serialNumber``, ``teamNumber``, ``comments``,
    ``systemTimeValid``, ``systemActive``, ``rslOn``, ``cpuTempC``,
    ``commsDisableCount``; then under ``can/<bus>`` (one table per bus, such
    as ``can/CAN_D0``): ``utilization``, ``busOffCount``, ``txErrors``,
    ``rxErrors``, ``txFullCount``; and under ``rail3v3``: ``voltageV``,
    ``currentA``, ``active``, ``faultCount``. SystemCore has only the 3.3 V
    rail.

    Args:
        can_buses: The CAN buses the robot uses. SystemCore has many
            (``CAN_D0`` to ``CAN_D19`` and ``CAN_S0`` to ``CAN_S4``); log
            the ones with devices on them.
    """

    def __init__(self, can_buses: Sequence[wpilib.CANPort] = (wpilib.CANPort.CAN_D0,)) -> None:
        self._table = telemetry.get_table("Health/Controller")
        self._buses = [(bus, self._table.get_table(f"can/{bus.name}")) for bus in can_buses]
        self._rail = self._table.get_table("rail3v3")

    def update(self) -> None:
        """Read and log the controller's status once."""
        rc = wpilib.RobotController
        self._table.log("serialNumber", rc.get_serial_number())
        self._table.log("teamNumber", rc.get_team_number())
        self._table.log("comments", rc.get_comments())
        self._table.log("systemTimeValid", rc.is_system_time_valid())
        self._table.log("systemActive", rc.is_sys_active())
        self._table.log("rslOn", rc.get_rsl_state())
        self._table.log_unit("cpuTempC", rc.get_cpu_temp(), "C")
        self._table.log("commsDisableCount", rc.get_comms_disable_count())

        for bus, table in self._buses:
            can = rc.get_can_status(bus)
            table.log("utilization", can.percent_bus_utilization)
            table.log("busOffCount", can.bus_off_count)
            table.log("txErrors", can.transmit_error_count)
            table.log("rxErrors", can.receive_error_count)
            table.log("txFullCount", can.tx_full_count)

        self._rail.log_unit("voltageV", rc.get_voltage_3v3(), "V")
        self._rail.log_unit("currentA", rc.get_current_3v3(), "A")
        self._rail.log("active", rc.get_enabled_3v3())
        self._rail.log("faultCount", rc.get_fault_count_3v3())
