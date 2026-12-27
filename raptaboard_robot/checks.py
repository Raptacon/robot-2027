"""
Checks: how the robot decides that a ``watch`` step worked.

Pick one of these and give it to :meth:`Checklist.watch`. Each takes a
function that reads the sensor, not its value now, so it can look again
every loop:

- :func:`moved`: turned or pushed far enough by hand.
- :func:`beam_break`: a beam was blocked, and then clear again.
- :func:`pressed`: a limit switch was pressed, and then let go.
- :func:`within`: a reading stayed close to a target.
- :func:`seen`: anything else, as a function that is true or false.

Example:
    >>> from raptaboard_robot import Checklist, beam_break, moved
    >>> feeder = Checklist("feeder", "Feeder")
    >>> feeder.watch("turn", "Turn the roller by hand", moved(lambda: 0.0, at_least=0.5, unit="turns"))
    >>> feeder.watch("beam", "Block the beam", beam_break(lambda: False), ask="Does it show broken?")

Each check but :func:`seen` also brings a widget to its step, showing what the
robot reads now: a light for a beam or a switch, a number for the others (for
:func:`moved`, how far it has moved since the step began). Once one of these
passes, the step waits for the operator to tap Next, so they see that it did;
:func:`seen` goes on by itself. ``acknowledge`` changes that for one step.

Writing your own (most teams never need to): a check is a function that takes
a :class:`Look` and yields, once a loop, what the operator should do now. It
gets the next :class:`Look` back, and returns a :class:`Found` when it knows.
:func:`seen` is the shortest example.
"""

from collections import deque
from collections.abc import Callable, Generator
from dataclasses import dataclass

FLICKER_CHANGES = 6
"""This many changes within a second is a flickering signal, not a hand."""

STEADY_S = 0.5
"""How long a beam or a switch must stay off again before its check ends, seconds. A loose wire doesn't."""


@dataclass(frozen=True)
class Look:
    """What a check is told each loop.

    Attributes:
        now: The time, seconds.
        answered: The operator has said yes to the step's question.
        last: The step's time is up: return a :class:`Found` now, or the step fails.
    """

    now: float
    answered: bool = False
    last: bool = False


@dataclass(frozen=True)
class Ask:
    """Yield this instead of text to have the operator asked now, before the check is finished.

    Keep yielding it until :attr:`Look.answered`. A check that never does is
    followed by the question. With no question on the step it counts as answered.

    Attributes:
        message: Shown with the question, such as what the robot saw.
    """

    message: str = ""


@dataclass(frozen=True)
class Found:
    """What a check found.

    Attributes:
        passed: Whether it worked.
        measured: What was measured, for the log, such as ``"moved 0.62 turns"``.
        reason: Why it failed.
    """

    passed: bool
    measured: str = ""
    reason: str = ""


@dataclass(frozen=True)
class Reading:
    """What a check reads, for the dashboard to show on its step.

    Attributes:
        read: Reads it: a number, or true and false.
        title: The widget's title.
        on: What true is called, such as ``"broken"``. Left out, it's a number.
        off: What false is called.
        unit: A number's units.
    """

    read: Callable[[], bool | float]
    title: str
    on: str = ""
    off: str = ""
    unit: str = ""

    def amount(self) -> str:
        """What a number reads now, as text with its unit. Empty for true and false."""
        return "" if self.on else _amount(self.read(), self.unit)


Watching = Generator[str | Ask, Look, Found]
"""A check that has started."""

Check = Callable[[Look], Watching]
"""A check that can be started, once for each try."""


@dataclass(frozen=True)
class CheckWithReading:
    """A check that also says what it reads. It's used like any other.

    Attributes:
        check: The check itself.
        reading: What it reads.
    """

    check: Check
    reading: Reading

    def __call__(self, look: Look) -> Watching:
        return self.check(look)


def _amount(value: float, unit: str) -> str:
    text = f"{value:.4g}"
    # "1.0 turns" reads right, "1 turns" doesn't.
    return f"{'1.0' if text == '1' and unit else text} {unit}".rstrip()


def moved(position: Callable[[], float], *, at_least: float, unit: str = "") -> Check:
    """Passes once a position has changed enough, either way, since the step began.

    Args:
        position: Reads the position, such as ``lambda: encoder.get()``.
        at_least: How far it must move, in the position's own units.
        unit: The units' name, for the message and the log.

    Example:
        >>> check = moved(lambda: 1.0, at_least=0.5, unit="turns")
    """

    start: float | None = None

    def so_far() -> float:
        # From where the step began, so it shows how much is left to go.
        return 0.0 if start is None else abs(position() - start)

    def watch(look: Look) -> Watching:
        nonlocal start
        start = position()
        # Written so that a reading that isn't a number (nan) never passes.
        while not (distance := abs(position() - start)) >= at_least:
            if look.last:
                return Found(False, f"moved {_amount(distance, unit)}", f"It has to move {_amount(at_least, unit)}")
            look = yield f"Move it at least {_amount(at_least, unit)}"
        return Found(True, f"moved {_amount(distance, unit)}")

    return CheckWithReading(watch, Reading(so_far, "Moved", unit=unit))


def within(value: Callable[[], float], target: float, *, tolerance: float, for_s: float = 0.5, unit: str = "") -> Check:
    """Passes once a reading has stayed close to a target for a while.

    Args:
        value: Reads the value.
        target: What it should be.
        tolerance: How far off it may be, either way.
        for_s: How long it has to stay there, seconds.
        unit: The units' name, for the message and the log.

    Example:
        >>> check = within(lambda: 12.6, 12.5, tolerance=0.3, unit="V")
    """

    def watch(look: Look) -> Watching:
        since = None
        while True:
            reading = value()
            if not abs(reading - target) <= tolerance:
                since = None
            elif since is None:
                since = look.now
            if since is not None and look.now - since >= for_s:
                return Found(True, f"{_amount(reading, unit)} for {look.now - since:.1f} s")
            if look.last:
                return Found(False, _amount(reading, unit), f"It has to stay within {tolerance:g} of {target:g}")
            look = yield f"Waiting for {_amount(target, unit)}"

    return CheckWithReading(watch, Reading(value, "Now", unit=unit))


def seen(condition: Callable[[], bool], message: str = "", *, measured: Callable[[], str] = str) -> Check:
    """Passes the first time a function is true: for anything the other checks don't cover.

    Args:
        condition: What to wait for, such as ``lambda: encoder.is_connected()``.
        message: What the operator should do meanwhile. Left out, the step's title says it.
        measured: Makes the text for the log, once it's true.

    Example:
        >>> check = seen(lambda: True, "Plug the camera in")
    """

    def watch(look: Look) -> Watching:
        while not condition():
            yield message
        return Found(True, measured())

    return watch


class _Signal:
    """A yes or no sensor, read once a loop, that notices when it flickers."""

    def __init__(self, read: Callable[[], bool], now: float) -> None:
        self._read = read
        self._changes: deque[float] = deque(maxlen=FLICKER_CHANGES)
        self.on = bool(read())
        self.since = now

    def look(self, now: float) -> bool:
        """Read it. Returns whether it's flickering."""
        on = bool(self._read())
        if on != self.on:
            self.on, self.since = on, now
            self._changes.append(now)
        return len(self._changes) == FLICKER_CHANGES and self._changes[-1] - self._changes[0] <= 1.0


def _on_then_off(
    read: Callable[[], bool], sticky: bool, title: str, on: str, off: str, do: str, keep: str, undo: str
) -> Check:
    """A sensor that goes on and off again; the texts say it in the sensor's own words."""

    def watch(look: Look) -> Watching:
        signal = _Signal(read, look.now)
        flickers = Found(False, f"{FLICKER_CHANGES} changes in a second", "The signal flickers: check the wiring")
        if signal.on:
            # Stuck on, which a cut wire can look like.
            return Found(False, f"{on} from the start", f"It read {on} before anyone touched it")
        while not signal.on:
            if look.last:
                return Found(False, f"stayed {off}", f"It never read {on}")
            look = yield do
            if signal.look(look.now):
                return flickers
        # Asked with it still on, unless it's sticky.
        while not sticky and not look.answered:
            look = yield Ask(keep) if signal.on else do
            if signal.look(look.now):
                return flickers
        began = signal.since
        while signal.on or look.now - signal.since < STEADY_S:
            if look.last and not signal.on:
                break  # Off in time.
            if look.last:
                return Found(False, f"stayed {on}", f"It never went back to {off}")
            look = yield undo
            if signal.look(look.now):
                return flickers
        measured = f"{on} for {max(signal.since - began, 0):.1f} s, then {off}"
        while not look.answered:
            look = yield Ask(f"Seen: {measured}")
        return Found(True, measured)

    return CheckWithReading(watch, Reading(read, title, on, off))


def beam_break(broken: Callable[[], bool], *, sticky: bool = False) -> Check:
    """Passes when a beam break sensor sees a hand come and go.

    It has to read clear first, then broken, then clear. The step's question
    is asked while the beam is still blocked, so one person holds their hand
    there and the other answers.

    Args:
        broken: Reads the sensor: true while the beam is blocked.
        sticky: For one person alone. The question comes after the beam is
            clear again, with what was seen.

    Example:
        >>> check = beam_break(lambda: False, sticky=True)
    """
    return _on_then_off(
        broken,
        sticky,
        title="Beam",
        on="broken",
        off="clear",
        do="Block the beam",
        keep="Keep the beam blocked",
        undo="Now take your hand out",
    )


def pressed(is_pressed: Callable[[], bool], *, sticky: bool = False) -> Check:
    """Passes when a limit switch is pressed and let go. It works like :func:`beam_break`.

    Args:
        is_pressed: Reads the switch: true while it's pressed.
        sticky: For one person alone. The question comes after the switch is
            let go, with what was seen.

    Example:
        >>> check = pressed(lambda: False)
    """
    return _on_then_off(
        is_pressed,
        sticky,
        title="Switch",
        on="pressed",
        off="released",
        do="Press the switch",
        keep="Keep the switch pressed",
        undo="Now let go of the switch",
    )
