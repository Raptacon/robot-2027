"""
Log an inputs dataclass with ``telemetry`` so it is recorded every loop.

Why?
    The IO layer fills an *inputs* dataclass with every sensor reading once
    per loop (see :mod:`subsystem.drivetrain.io`). Logging that same object
    means the wpilog shows exactly what the code saw, and AdvantageScope can
    graph any field.

    Each field becomes one value in a telemetry table, for example
    ``Drive/Module/frontLeft/drive_velocity_mps``. Fields that are ``float``,
    ``int`` or ``bool`` are supported.

Example:
    >>> from dataclasses import dataclass
    >>> import telemetry
    >>> from utils.inputs_publisher import InputsPublisher
    >>> @dataclass
    ... class ArmInputs:
    ...     angle_rad: float = 0.0
    ...     at_limit: bool = False
    >>> publisher = InputsPublisher("Arm", ArmInputs)
    >>> publisher.publish(ArmInputs(angle_rad=1.5, at_limit=True))
"""

import dataclasses
import typing

import telemetry


class InputsPublisher:
    """Logs every field of one inputs dataclass into a telemetry table.

    Create one per device (for example one per swerve module) when the robot
    starts, then call :meth:`publish` once per loop right after
    ``update_inputs``.

    Args:
        prefix: The telemetry table path, like ``"Drive/Module/frontLeft"``.
        inputs_type: The dataclass type (not an instance), like ``ModuleInputs``.

    Raises:
        TypeError: If a field isn't ``float``, ``int`` or ``bool``.
    """

    def __init__(self, prefix: str, inputs_type: type) -> None:
        hints = typing.get_type_hints(inputs_type)
        self._names: list[str] = []
        for field in dataclasses.fields(inputs_type):
            kind = hints[field.name]
            if kind not in (bool, int, float):
                raise TypeError(f"{inputs_type.__name__}.{field.name}: can't publish type {kind!r}")
            self._names.append(field.name)
        self._table = telemetry.get_table(prefix.strip("/"))

    def publish(self, inputs: typing.Any) -> None:
        """Log every field of ``inputs``."""
        for name in self._names:
            self._table.log(name, getattr(inputs, name))
