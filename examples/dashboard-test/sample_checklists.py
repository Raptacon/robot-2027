"""Sample checkout checklists with pretend sensors, for trying a dashboard's checklist screen alone.

The lists are written with ``raptaboard_robot`` as a team's own would be. Only
the sensors are made up: each acts a few seconds after its step starts, as if
someone at the robot did what the step says. Some fail on the first try, so
"Try again" can be tried too:

- **Lower beam:** blocked 2 s after the step starts, for 4 s, then clear.
- **Upper beam:** flickers on the first try, as a loose wire would.
- **Hood switch:** pressed for 1 s, then let go. One person can do it.
- **Intake sensor:** stuck on for the first try, as a cut wire can look.
- **Wheel:** never turns on the first try, so the step runs out of time.

Two steps are real: connect the Driver Station before the sensors, and disable
the robot after them. Each passes by itself as soon as robot code sees it, so nobody has
to tap anything. No step enables the robot, as none runs a motor yet.

Nothing here moves a robot.
"""

import sys
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

# raptaboard_robot is in the repo's top folder. Last, so this example's own files come first.
sys.path.append(str(Path(__file__).parent.parent.parent))

from raptaboard_robot import Checklist, beam_break, moved, pressed, seen  # noqa: E402
from raptaboard_robot.checkout import Checkout  # noqa: E402

BATTERY = "/DashTest/BatteryVoltage"
"""The pretend battery's topic, to show beside a step."""


class PretendSensor:
    """A sensor that acts by itself each time its step starts.

    Args:
        acts: Gives the reading from the time since the step started (s) and
            which try it is, from 1.
        clock: Gives the time (s).
    """

    def __init__(self, acts: Callable[[float, int], Any], clock: Callable[[], float] = time.monotonic) -> None:
        self._acts = acts
        self._clock = clock
        self._began = 0.0
        self.tries = 0

    def read(self) -> Any:
        """The reading now."""
        return self._acts(self._clock() - self._began, self.tries)

    def during(self, check: Callable) -> Callable:
        """The same check, starting the sensor's act when the step does."""

        def watch(look):
            self._began = self._clock()
            self.tries += 1
            return (yield from check(look))

        return watch


def blocked(seconds: float, tries: int) -> bool:
    """A hand in the beam for 4 s of every 8, from 2 s on."""
    return seconds % 8.0 >= 2.0 and seconds % 8.0 < 6.0


def loose_wire(seconds: float, tries: int) -> bool:
    """Like :func:`blocked`, but it flickers ten times a second on odd tries."""
    return blocked(seconds, tries) and (tries % 2 == 0 or int(seconds * 20.0) % 2 == 0)


def tapped(seconds: float, tries: int) -> bool:
    """A switch pressed for 1 s."""
    return 2.0 <= seconds < 3.0


def cut_wire(seconds: float, tries: int) -> bool:
    """Reads blocked from the start on odd tries."""
    return tries % 2 == 1 or blocked(seconds, tries)


def turned(seconds: float, tries: int) -> float:
    """A wheel's turns: still on odd tries, else half a turn a second from 1 s on."""
    return 0.0 if tries % 2 == 1 else max(0.0, seconds - 1.0) / 2.0


def sample_checklist(
    connected: Callable[[], bool], enabled: Callable[[], bool], clock: Callable[[], float] = time.monotonic
) -> Checklist:
    """The list to start: a check after a match, with two subsystems' lists in it.

    Args:
        connected: Reads whether the Driver Station is connected.
        enabled: Reads whether the robot is enabled.
        clock: Gives the time (s), for the pretend sensors.
    """

    def sensor(acts: Callable[[float, int], Any]) -> PretendSensor:
        return PretendSensor(acts, clock)

    lower, upper, hood = sensor(blocked), sensor(loose_wire), sensor(tapped)
    feeder = Checklist(
        "sample-feeder",
        "Feeder",
        when="repair",
        text="Its two beam breaks and the hood's limit switch. Best with two people: one at the robot, one here.",
        skip_reasons=["Feeder is off the robot"],
    )
    feeder.watch(
        "lower-beam",
        "Block the lower beam",
        lower.during(beam_break(lower.read)),
        "One person holds a hand in the beam, the other watches here.",
        ask="Is your hand in the beam, and does it show broken?",
    )
    feeder.watch(
        "upper-beam",
        "Block the upper beam",
        upper.during(beam_break(upper.read)),
        "This one has a loose wire: it fails first, then works.",
        ask="Is your hand in the beam, and does it show broken?",
    )
    feeder.watch(
        "hood",
        "Press the hood's lower limit switch",
        hood.during(pressed(hood.read, sticky=True)),
        "One person can do this one: the question comes afterwards.",
        ask="Did you press it once?",
    )

    sees, wheel = sensor(cut_wire), sensor(turned)
    intake = Checklist(
        "sample-intake", "Intake", when="repair", text="Its sensor, wheel and belts. Everything is moved by hand."
    )
    intake.watch(
        "note-sensor",
        "Block the intake's sensor",
        sees.during(beam_break(sees.read, sticky=True)),
        "It reads blocked before anyone touches it at first, as with a cut wire.",
        ask="Did it show blocked only while you blocked it?",
    )
    intake.watch(
        "wheel",
        "Turn the intake's wheel by hand",
        wheel.during(moved(wheel.read, at_least=1.0, unit="turns")),
        "A full turn. It doesn't move on the first try and runs out of time.",
        limit_s=6.0,
    )
    intake.confirm("belts", "Belts are tight", "Push each belt with a finger: it gives about a centimeter.")

    after_match = Checklist(
        "sample-after-match",
        "After match (sample)",
        when="match",
        text="Pretend sensors: nothing on the robot moves. Put it on blocks anyway, for the habit.",
    )
    after_match.confirm("loose", "Nothing loose or bent", "Walk round the robot. Look at the bumpers, belts and wires.")
    after_match.enter(
        "resting", "Battery's resting voltage", "From the battery beak.", unit="V", low=0, high=15, live=[BATTERY]
    )
    after_match.watch(
        "connect",
        "Power on and connect",
        seen(connected, "Waiting for the Driver Station", measured=lambda: "connected"),
        "Passes by itself once the Driver Station is connected, so at once if it already is.",
    )
    after_match.sublist(feeder)
    after_match.sublist(intake)
    after_match.watch(
        "disable",
        "Disable the robot",
        seen(lambda: not enabled(), "Disable the robot", measured=lambda: "disabled"),
        "Passes by itself, so at once if it already is.",
    )
    after_match.enter("remember", "Anything for the next match?", words=True, skip_reasons=["Nothing to add"])
    # Last, as robot code keeps the run: powering off to change the battery ends it.
    after_match.enter(
        "battery",
        "Enter battery number",
        "The one that goes in next. Change it after this step, once the list is done.",
        low=1,
        high=99,
    )
    return after_match


class SampleCheckout:
    """Puts the sample list on the dashboard, and suggests it each time the robot is disabled after being enabled.

    Args:
        folder: Where to keep the last run's number and the names used.
    """

    def __init__(self, folder: Path) -> None:
        self._connected = False
        self._was_enabled = False
        self.list = sample_checklist(lambda: self._connected, lambda: self._was_enabled)
        self.checkout = Checkout(folder)
        self.checkout.add(self.list)

    def periodic(self, *, enabled: bool, connected: bool) -> None:
        """Keep the run going. Call this every loop.

        Args:
            enabled: Whether the robot is enabled.
            connected: Whether the Driver Station is connected.
        """
        self._connected = connected
        if self._was_enabled and not enabled:
            self.checkout.offer(self.list)
        self._was_enabled = enabled
        self.checkout.periodic(enabled=enabled)
