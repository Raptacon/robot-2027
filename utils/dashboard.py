"""
Dashboard choosers and buttons, in one place.

RobotPy 2027 removed ``SendableChooser`` and ``SmartDashboard``. Their
replacement is :class:`tunables.Selectable` (a chooser) and tunable values
(a button). This file wraps them so the rest of the robot code only knows
:class:`Choice`, :func:`button` and :func:`toggle`; if a later 2027 release changes the
tunables, only this file changes.

A dashboard shows a :class:`Choice` as a dropdown under ``/Tunables/<key>/``
(raptaboard, Elastic and AdvantageScope also see the older ``String Chooser``
copy under ``/SmartDashboard/<key>/``).

Example:
    >>> from utils.dashboard import Choice
    >>> choice = Choice("Auto mode", default="Leave")
    >>> choice.add("Two piece")
    >>> choice.options
    ['Leave', 'Two piece']
    >>> choice.selected()
    'Leave'
"""

from collections.abc import Callable

import commands2
import tunables
from ntcore.util import SelectableControl


class Choice:
    """A dashboard dropdown of names.

    Args:
        key: Its name on the dashboard, such as ``"Auto mode"``.
        default: The name picked until someone picks another.
        on_change: Called with the new name each time the dashboard picks
            one.

    Attributes:
        options: Every name, in the order added.
    """

    def __init__(self, key: str, default: str, on_change: Callable[[str], None] | None = None) -> None:
        self._key = key
        self._selectable: tunables.Selectable[str] = tunables.Selectable()
        self._selectable.add_default(default, default)
        self.options = [default]
        if on_change is not None:
            self._selectable.on_change(lambda name, _value: on_change(name))
        self._control: SelectableControl | None = None

    def add(self, name: str) -> None:
        """Add a name to the dropdown."""
        self._selectable.add(name, name)
        self.options.append(name)

    def selected(self) -> str:
        """The name picked now (the default until the dashboard picks one)."""
        return self._selectable.get_selected() or self.options[0]

    def pick(self, name: str) -> None:
        """Pick a name from code, the way the dashboard does (it takes effect on the next loop).

        Args:
            name: One of :attr:`options`.
        """
        if self._control is None:
            self._control = SelectableControl(self._key)
        self._control.set_selected(name)

    def publish(self) -> None:
        """Show the dropdown on the dashboard."""
        tunables.publish(self._key, self._selectable)


def button(key: str, command: commands2.Command) -> tunables.Tunable:
    """Show a dashboard button that schedules ``command`` when pressed.

    The dashboard sets a boolean to ``True``; this starts the command and
    puts the boolean back to ``False``, so the button can be pressed again.

    Args:
        key: Its name on the dashboard, such as ``"Characterization/Calibrate offsets"``.
        command: What to run.

    Returns:
        The boolean tunable behind the button.
    """

    def pressed(value: bool) -> None:
        if value:
            command.schedule()
            switch.set(False)

    switch = tunables.add_boolean(key, False, on_tune=pressed)
    return switch


def toggle(key: str, command: commands2.Command) -> tunables.Tunable:
    """Show a dashboard switch that is on while ``command`` runs.

    Turning it on starts the command and turning it off cancels it. A command
    that ends by itself, or is canceled by something else, turns it off.

    Args:
        key: Its name on the dashboard, such as ``"Characterization/Loosen wheels"``.
        command: What to run while it's on. Don't use it anywhere else.

    Returns:
        The boolean tunable behind the switch.
    """
    running = command.finally_do(lambda _interrupted: switch.set(False))

    def flipped(value: bool) -> None:
        if value:
            running.schedule()
        else:
            running.cancel()

    switch = tunables.add_boolean(key, False, on_tune=flipped)
    return switch
