"""A pretend SystemCore alerts server, for testing dashboards in the simulator.

On a real SystemCore, WPILib's ``Alert`` goes through the HAL to the
controller's own NetworkTables server (not robot code's), on **port 6810**.
Each alert there is two topics::

    /Netcomm/Alerts/<group>/<level>/<name>/active   int: 0 while off, else
                                                     the time it came on (µs)
    /Netcomm/Alerts/<group>/<level>/<name>/text     string

with ``<level>`` 0 for HIGH (an error), 1 for MEDIUM (a warning) and 2 for LOW
(an info). Robot code's alerts are in the group ``Alerts`` unless made with a
group of their own; SystemCore adds its own groups, such as ``CTRE`` for
Phoenix 6 device faults (``CTRE/<level>/<Device> <id> ("<bus>") <Kind>``).

The simulator has no such server (in the RobotPy 2027 beta, alerts only show
in the sim GUI), so this class plays it: it copies the ``Alert`` objects it's
given into that format on an NT instance of its own. Robot code can't list
every alert, so it copies only the ones it's handed.

    >>> import ntcore
    >>> from wpiutil import Alert
    >>> inst = ntcore.NetworkTableInstance.create()
    >>> fault = Alert("Alerts", "encoder", "Encoder lost", Alert.Level.HIGH)
    >>> fake = FakeSystemCoreAlerts(inst, [("Alerts", "encoder", fault)])
    >>> fake.topic_prefix("Alerts", "encoder", fault)
    '/Netcomm/Alerts/Alerts/0/encoder'

Not for competition code: robot.py only starts it in simulation.
"""

from __future__ import annotations

import ntcore
import wpiutil
from wpiutil import Alert

PORT = 6810
"""SystemCore's own NT server's port (robot code's is 5810)."""
ROOT = "/Netcomm/Alerts"
LEVELS = {Alert.Level.HIGH: 0, Alert.Level.MEDIUM: 1, Alert.Level.LOW: 2}
"""Each ``Alert.Level``'s number in a topic's path."""


class FakeSystemCoreAlerts:
    """Copies ``Alert`` objects into SystemCore's ``/Netcomm/Alerts/`` topics.

    Args:
        inst: the NT instance to publish on (one serving :data:`PORT` in sim;
            any instance in tests).
        alerts: ``(group, name, alert)`` for each alert to copy. ``Alert``
            doesn't say its own group and name, so they're given here.
    """

    def __init__(self, inst: ntcore.NetworkTableInstance, alerts: list[tuple[str, str, Alert]]) -> None:
        self.inst = inst
        self._alerts = []
        for group, name, alert in alerts:
            prefix = self.topic_prefix(group, name, alert)
            active = inst.get_integer_topic(prefix + "/active").publish()
            active.set(0)
            text = inst.get_string_topic(prefix + "/text").publish()
            text.set(alert.get_text())
            self._alerts.append((alert, active, text, [0]))

    @staticmethod
    def topic_prefix(group: str, name: str, alert: Alert) -> str:
        """The alert's topics' common start, ``/Netcomm/Alerts/<group>/<level>/<name>``."""
        return f"{ROOT}/{group}/{LEVELS[alert.get_level()]}/{name}"

    @classmethod
    def serve(cls, alerts: list[tuple[str, str, Alert]]) -> FakeSystemCoreAlerts:
        """Start an NT server of its own on :data:`PORT` and copy ``alerts`` to it."""
        inst = ntcore.NetworkTableInstance.create()
        inst.start_server(persist_filename="", port=PORT)
        return cls(inst, alerts)

    def periodic(self) -> None:
        """Copy each alert's state now: ``active`` gets the time it came on (µs)."""
        for alert, active, text, on_since in self._alerts:
            if alert.get():
                if on_since[0] == 0:
                    on_since[0] = max(wpiutil.now(), 1)
            else:
                on_since[0] = 0
            active.set(on_since[0])
            text.set(alert.get_text())
