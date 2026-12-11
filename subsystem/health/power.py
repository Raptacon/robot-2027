"""Battery, brownout and power distribution (PDP/PDH) telemetry."""

import logging

import telemetry
import wpilib


class PowerBlock:
    """Logs the battery and, when one is on the CAN bus, the PDP's voltage, current and channels.

    Logged to ``Health/Power``: ``batteryV``, ``inputV``, ``brownedOut`` and
    under ``pdp``: ``voltageV``, ``totalCurrentA``, ``temperatureC``,
    ``hasStickyFaults``, ``channelCurrentsA`` (one value per channel),
    ``totalPowerW`` and ``totalEnergyJ``.
    """

    def __init__(self) -> None:
        self._log = logging.getLogger(__name__)
        self._table = telemetry.get_table("Health/Power")
        self._pdp_table = self._table.get_table("pdp")
        # A PDP may be missing (bench testing without a CAN bus)
        try:
            self._pdp: wpilib.PowerDistribution | None = wpilib.PowerDistribution(wpilib.CANPort.CAN_D0)
        except Exception as e:
            self._log.warning("No PDP/PDH found, PDP telemetry disabled: %s", e)
            self._pdp = None

    def update(self) -> None:
        """Read and log the battery and PDP values once."""
        rc = wpilib.RobotController
        self._table.log_unit("batteryV", rc.get_battery_voltage(), "V")
        self._table.log_unit("inputV", rc.get_input_voltage(), "V")
        self._table.log("brownedOut", rc.is_browned_out())
        if self._pdp is not None:
            self._log_pdp(self._pdp)

    def _log_pdp(self, pdp: wpilib.PowerDistribution) -> None:
        try:
            faults = pdp.get_sticky_faults()
            currents = [pdp.get_current(i) for i in range(pdp.get_num_channels())]
            self._pdp_table.log_unit("voltageV", pdp.get_voltage(), "V")
            self._pdp_table.log_unit("totalCurrentA", pdp.get_total_current(), "A")
            self._pdp_table.log_unit("temperatureC", pdp.get_temperature(), "C")
            self._pdp_table.log(
                "hasStickyFaults",
                any(
                    [
                        faults.brownout,
                        faults.can_bus_off,
                        faults.can_warning,
                        faults.hardware_fault,
                        faults.firmware_fault,
                        faults.has_reset,
                    ]
                ),
            )
            self._pdp_table.log("channelCurrentsA", currents, element_type=float)
            self._pdp_table.log_unit("totalPowerW", pdp.get_total_power(), "W")
            self._pdp_table.log_unit("totalEnergyJ", pdp.get_total_energy(), "J")
        except Exception as e:
            self._log.warning("PDP read failed, disabling PDP telemetry: %s", e)
            self._pdp = None
