"""Alliance, station, mode and match information from the Driver Station."""

import telemetry
import wpilib


class DriverStationBlock:
    """Logs the Driver Station's state to ``Health/DriverStation``.

    Values: ``alliance`` ("Red", "Blue" or "None"), ``station`` ("Red2"),
    ``mode`` ("Utility, disabled"), ``enabled``, ``autonomous``, ``teleop``, ``utility``, ``fmsAttached``,
    ``dsAttached``, ``matchTimeS``, ``matchNumber`` and ``eventName``.
    """

    def __init__(self) -> None:
        self._table = telemetry.get_table("Health/DriverStation")

    def update(self) -> None:
        """Read and log the Driver Station state once."""
        match = wpilib.MatchState
        state = wpilib.RobotState

        alliance = {wpilib.Alliance.RED: "Red", wpilib.Alliance.BLUE: "Blue"}.get(match.get_alliance(), "None")
        location = match.get_location()
        self._table.log("alliance", alliance)
        self._table.log("station", f"{alliance}{location}" if location else alliance)
        name = "Autonomous" if state.is_autonomous() else "Utility" if state.is_utility() else "Teleop"
        self._table.log("mode", f"{name}, {'enabled' if state.is_enabled() else 'disabled'}")
        self._table.log("enabled", state.is_enabled())
        self._table.log("autonomous", state.is_autonomous())
        self._table.log("teleop", state.is_teleop())
        self._table.log("utility", state.is_utility())
        self._table.log("fmsAttached", state.is_fms_attached())
        self._table.log("dsAttached", state.is_ds_attached())
        self._table.log_unit("matchTimeS", match.get_match_time(), "s")
        self._table.log("matchNumber", match.get_match_number())
        self._table.log("eventName", match.get_event_name())
