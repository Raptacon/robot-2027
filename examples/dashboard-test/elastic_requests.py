"""Asks the dashboard to show a tab or a message, as Elastic's robot library does (simulation only).

The topics and formats are Elastic's own (``elasticlib.py`` in
https://github.com/Gold872/elastic_dashboard), so any dashboard that reads them
can be tried: ``/Elastic/SelectedTab`` holds a tab's name or number, and
``/Elastic/RobotNotifications`` a message as JSON. Real robot code would use
Elastic's library.

A dashboard that switched tabs by itself would be hard to work with, so nothing
is asked for until a dashboard sets one of two booleans, which the robot sets
back to false:

- ``/DashTest/ShowCameras``: shows the ``Cameras`` tab for 5 s, then ``Writing``.
- ``/DashTest/SendNotification``: sends a message; an info, a warning, then an error.
"""

from __future__ import annotations

import json

import ntcore

SHOWN_TAB = "Cameras"
BACK_TO_TAB = "Writing"
SHOWN_S = 5.0
MESSAGES = [
    ("INFO", "Auto finished", "Scored 3 of 4 fuel in 14.2 s"),
    ("WARNING", "Battery low", "11.4 V: change it before the next match"),
    ("ERROR", "Arm stopped", "Its encoder isn't answering. Drive home and check the cable."),
]
MESSAGE_MS = 5000


class ElasticRequests:
    """Publishes Elastic's request topics; call :meth:`periodic` every loop.

    Args:
        inst: the robot's NetworkTables.
        prefix: where the two booleans go, such as ``/DashTest/``.
    """

    def __init__(self, inst: ntcore.NetworkTableInstance, prefix: str) -> None:
        # Asking for the same tab twice, or sending the same message, counts twice.
        every = ntcore.PubSubOptions(send_all=True, keep_duplicates=True)
        self._tab = inst.get_string_topic("/Elastic/SelectedTab").publish(every)
        self._message = inst.get_string_topic("/Elastic/RobotNotifications").publish(every)
        self._show = _Button(inst, prefix + "ShowCameras")
        self._send = _Button(inst, prefix + "SendNotification")
        self._back_at_s: float | None = None
        self._sent = 0

    def periodic(self, now_s: float) -> None:
        """Do what the dashboard's buttons ask, at time ``now_s`` (seconds)."""
        if self._show.pressed():
            self._tab.set(SHOWN_TAB)
            self._back_at_s = now_s + SHOWN_S
        if self._back_at_s is not None and now_s >= self._back_at_s:
            self._tab.set(BACK_TO_TAB)
            self._back_at_s = None
        if self._send.pressed():
            level, title, description = MESSAGES[self._sent % len(MESSAGES)]
            self._sent += 1
            message = {"level": level, "title": title, "description": description}
            message |= {"displayTime": MESSAGE_MS, "width": 350.0, "height": -1.0}
            self._message.set(json.dumps(message))


class _Button:
    """A boolean a dashboard sets, and the robot sets back."""

    def __init__(self, inst: ntcore.NetworkTableInstance, name: str) -> None:
        topic = inst.get_boolean_topic(name)
        self._reset = topic.publish()
        self._reset.set_default(False)
        self._value = topic.subscribe(False)

    def pressed(self) -> bool:
        """Whether it was pressed since the last call."""
        if not self._value.get():
            return False
        self._reset.set(False)
        return True
