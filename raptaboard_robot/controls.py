"""
The controller button a person holds to let a checklist step, or a page, run motors.

The button goes the way driving does, from the Driver Station to the robot, so
a dashboard that freezes can't keep a motor running. Any controller works; it
doesn't need to be one the robot code already uses.

Example:
    >>> from raptaboard_robot import controller_button
    >>> spin = controller_button(0, "face_down")
    >>> spin.name
    'A on controller 0'
"""

from collections.abc import Callable
from dataclasses import dataclass

import wpilib

BUTTONS = {
    "face_down": "A",
    "face_right": "B",
    "face_left": "X",
    "face_up": "Y",
    "left_bumper": "Left bumper",
    "right_bumper": "Right bumper",
    "back": "Back",
    "start": "Start",
    "left_stick": "Left stick",
    "right_stick": "Right stick",
    "dpad_up": "D-pad up",
    "dpad_down": "D-pad down",
    "dpad_left": "D-pad left",
    "dpad_right": "D-pad right",
}
"""Each button by its place, as WPILib's ``Gamepad`` names it, and what an Xbox controller calls it."""


@dataclass(frozen=True)
class ControllerButton:
    """A button on a controller. Made by :func:`controller_button`.

    Attributes:
        port: The controller's number in the Driver Station, from 0.
        button: Its place, one of :data:`BUTTONS`.
        label: What's printed on it.
        pressed: Reads whether it's down now.
        connected: Reads whether the controller is plugged in.
    """

    port: int
    button: str
    label: str
    pressed: Callable[[], bool]
    connected: Callable[[], bool]

    @property
    def name(self) -> str:
        """The button and its controller, for the operator."""
        return f"{self.label} on controller {self.port}"


def controller_button(port: int, button: str, *, label: str = "") -> ControllerButton:
    """A button for :meth:`Checklist.run` or :meth:`Page.control`.

    Args:
        port: The controller's number in the Driver Station, from 0.
        button: Its place, one of :data:`BUTTONS`: ``"face_down"`` is A on an Xbox controller.
        label: What's printed on it, such as ``"Cross"``. Left out, the Xbox name.

    Raises:
        ValueError: If there is no such button or port.
    """
    if button not in BUTTONS:
        raise ValueError(f"There is no button {button!r}. Use one of {', '.join(BUTTONS)}.")
    if not 0 <= port <= 5:
        raise ValueError(f"Controllers are numbered 0 to 5, not {port}.")
    pad = wpilib.Gamepad(port)
    which = getattr(wpilib.Gamepad.Button, button.upper())
    return ControllerButton(port, button, label or BUTTONS[button], lambda: pad.get_button(which), pad.is_connected)
