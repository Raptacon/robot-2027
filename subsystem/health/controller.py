"""The SystemCore itself: temperature, CAN bus status, comms and the 3.3 V rail."""

import telemetry
import wpilib


class ControllerBlock:
    """Logs the robot controller's status to ``Health/Controller``.

    Values: ``systemActive``, ``rslOn``, ``cpuTempC``, ``commsDisableCount``,
    then under ``can``: ``utilization``, ``busOffCount``, ``txErrors``,
    ``rxErrors``, ``txFullCount`` (CAN bus D0), and under ``rail3v3``:
    ``voltageV``, ``currentA``, ``active``, ``faultCount``. SystemCore has
    only the 3.3 V rail.
    """

    def __init__(self) -> None:
        self._table = telemetry.get_table("Health/Controller")
        self._can = self._table.get_table("can")
        self._rail = self._table.get_table("rail3v3")

    def update(self) -> None:
        """Read and log the controller's status once."""
        rc = wpilib.RobotController
        self._table.log("systemActive", rc.is_sys_active())
        self._table.log("rslOn", rc.get_rsl_state())
        self._table.log_unit("cpuTempC", rc.get_cpu_temp(), "C")
        self._table.log("commsDisableCount", rc.get_comms_disable_count())

        can = rc.get_can_status(wpilib.CANPort.CAN_D0)
        self._can.log("utilization", can.percent_bus_utilization)
        self._can.log("busOffCount", can.bus_off_count)
        self._can.log("txErrors", can.transmit_error_count)
        self._can.log("rxErrors", can.receive_error_count)
        self._can.log("txFullCount", can.tx_full_count)

        self._rail.log_unit("voltageV", rc.get_voltage_3v3(), "V")
        self._rail.log_unit("currentA", rc.get_current_3v3(), "A")
        self._rail.log("active", rc.get_enabled_3v3())
        self._rail.log("faultCount", rc.get_fault_count_3v3())
