"""
Runs the motors of a page's controls (:meth:`Page.control`), and keeps everything else off them.

You don't need this file to make a page, and using it is a choice: a page can also just say what
your own buttons do (:meth:`Page.hint`), which runs nothing. It works by itself once a page with
controls is published and the command scheduler runs: :class:`PageMotors` is a
subsystem, so the scheduler calls it every loop.

A button only counts for the page that's open. raptaboard says which that is on
``/raptaboard/OpenPage``, and the robot decides the rest, and says it on
``/raptaboard/PageControls``. Holding the button goes through the Driver Station,
never the dashboard. When raptaboard closes, no page is open and the motors stop.

It also says which of the open page's hints have their button down, so raptaboard can light them.
That's only reading: it owns nothing and works in any mode.
"""

import json
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import commands2
import ntcore
import wpilib

from raptaboard_robot.catalog import PageError
from raptaboard_robot.controls import ControllerButton
from raptaboard_robot.motors import (
    LOOPS_WITHOUT_WORD,
    Others,
    Owner,
    before_a_step,
    in_the_way,
    may_run,
    to_do_first,
    unplugged,
)

if TYPE_CHECKING:
    from raptaboard_robot.pages import Page

OPEN_PAGE = "/raptaboard/OpenPage"
"""The dashboard's topic for the id of the page it shows. Empty for none."""

STATE = "/raptaboard/PageControls"
"""The robot's topic for what the open page's controls do."""

LONGEST_S = 600.0
"""The longest ``limit_s``, seconds."""


@dataclass(frozen=True)
class Control:
    """One of a page's buttons. Made by :meth:`Page.control`."""

    title: str
    command: commands2.Command
    button: ControllerButton
    limit_s: float
    toggle: bool

    def to_dict(self) -> dict[str, Any]:
        """What the dashboard is told about it."""
        return {
            "title": self.title,
            "control": "toggle" if self.toggle else "hold",
            "controller": self.button.to_dict(),
            "limit_s": self.limit_s,
        }


class Controls:
    """Everything one page's buttons run.

    Attributes:
        page: The page.
        all: Its controls, in the order they were added.
        owner: The command that has their subsystems while the page is open.
    """

    def __init__(self, page: "Page") -> None:
        self.page = page
        self.all: list[Control] = []
        self.owner = Owner(f"Page: {page.title}")
        self._has_idle = False
        # Now, as publishing may happen in a subsystem's periodic, too late for a new subsystem.
        page_motors()

    def add(
        self,
        title: str,
        command: commands2.Command,
        button: ControllerButton,
        limit_s: float,
        toggle: bool,
        also_own: tuple[commands2.Subsystem, ...],
    ) -> None:
        """Add a control. The arguments are :meth:`Page.control`'s."""
        where = f"{self.page.title}, control {title!r}"
        if not title.strip():
            raise PageError(f"{self.page.title}: a control needs a title.")
        if not 0 < limit_s <= LONGEST_S:
            raise PageError(f"{where}: limit_s has to be more than 0 and at most {LONGEST_S:g} s, not {limit_s}.")
        if not command.get_requirements():
            raise PageError(f"{where}: its command has no subsystem, so nothing would keep other commands off it.")
        for other in self.all:
            if (other.button.port, other.button.button) == (button.port, button.button):
                raise PageError(f"{where}: {button.name} is already for {other.title!r}.")
        self._take(where, command, also_own)
        self.all.append(Control(title.strip(), command, button, float(limit_s), toggle))

    def set_idle(self, command: commands2.Command) -> None:
        """Set what runs between presses."""
        where = f"{self.page.title}, idle"
        if self._has_idle:
            raise PageError(f"{where}: it has one already.")
        self._take(where, command, ())
        self.owner.set_idle(command)
        self._has_idle = True

    def _take(self, where: str, command: commands2.Command, also_own: tuple[commands2.Subsystem, ...]) -> None:
        try:
            self.owner.add(command, also_own=also_own)
        except commands2.IllegalCommandUse as error:
            raise PageError(f"{where}: its command is used somewhere else too. Make a new one for the page.") from error

    def start(self, nt: ntcore.NetworkTableInstance) -> None:
        """The page is published: its buttons count whenever it's open."""
        page_motors().add(self, nt)


class PageMotors(commands2.Subsystem):
    """Watches which page is open, and runs what its buttons ask for."""

    def __init__(self) -> None:
        super().__init__()
        self.set_name("PageControls")
        self._pages: list[Controls] = []
        self._hinted: list[Page] = []
        self._open: ntcore.StringSubscriber | None = None
        self._state: ntcore.StringPublisher | None = None
        self._sent = ""
        self._others = Others("a page's button")
        self._up: Controls | None = None
        self._down: set[Control] = set()
        """The buttons that have to be let go before they count."""
        self._running: Control | None = None
        self._ran_from = 0.0
        self._why_stopped = ""
        self._wait = 0

    def add(self, controls: Controls, nt: ntcore.NetworkTableInstance) -> None:
        """Take in a page that was just published."""
        self._connect(nt)
        if controls not in self._pages:
            self._pages.append(controls)

    def add_hints(self, page: "Page", nt: ntcore.NetworkTableInstance) -> None:
        """Take in a published page with hints to light."""
        self._connect(nt)
        if page not in self._hinted:
            self._hinted.append(page)

    def _connect(self, nt: ntcore.NetworkTableInstance) -> None:
        if self._open is None:
            self._open = nt.get_string_topic(OPEN_PAGE).subscribe("")
            self._state = nt.get_string_topic(STATE).publish_ex("json", {})

    def give_way(self) -> None:
        """A checklist's step needs its motors now: stop, and wait until it's done."""
        self._wait = LOOPS_WITHOUT_WORD
        self._release()

    def periodic(self) -> None:
        """One loop. The scheduler calls it."""
        if self._open is None:
            return
        # Taken back pages are dropped; publishing one again adds it again.
        self._pages = [controls for controls in self._pages if controls.page.published]
        self._hinted = [page for page in self._hinted if page.published]
        self._wait = max(0, self._wait - 1)
        now = wpilib.Timer.get_monotonic_timestamp()
        # Once raptaboard has gone, so has its topic.
        open_page = self._open.get() if self._open.get_topic().exists() else ""
        controls = next((c for c in reversed(self._pages) if c.all and c.page.id == open_page), None)
        self._show(self._look(controls, now) | self._lit(open_page))

    def _lit(self, open_page: str) -> dict[str, Any]:
        page = next((page for page in reversed(self._hinted) if page.id == open_page), None)
        pressed = page.hints_in_use() if page is not None else []
        return {"page": open_page, "pressed": pressed} if pressed else {}

    def _look(self, page: Controls | None, now: float) -> dict[str, Any]:
        """Decide what runs.

        Returns:
            What the dashboard is told.
        """
        if page is not self._up:
            self._release()
            self._up, self._down, self._why_stopped = page, set() if page is None else set(page.all), ""
        if page is None:
            return {}
        if self._wait:
            return self._blocked("The checklist's step has the motors now")
        if not may_run():
            return self._blocked(to_do_first(*(control.button for control in page.all)))
        if page.owner.lost:
            self._stop("Something else stopped it")
        if not page.owner.is_scheduled():
            page.owner.schedule()
            if not page.owner.is_scheduled():
                return self._blocked(in_the_way(page.owner))
            self._others.watch(True)
        self._press(page, now)
        page.owner.move(None if self._running is None else self._running.command)
        self._others.look(self._running is not None)
        return self._says(page)

    def _press(self, page: Controls, now: float) -> None:
        there = {control for control in page.all if control.button.connected()}
        pressed = {control for control in there if control.button.pressed()}
        new = [control for control in page.all if control in pressed and control not in self._down]
        # A controller plugged back in starts nothing either.
        self._down = pressed | (set(page.all) - there)
        running = self._running
        if running is None:
            if new:
                self._running, self._ran_from, self._why_stopped = new[0], now, ""
        elif running not in there:
            self._stop("Its controller was unplugged")
        elif running.toggle and running in new or not running.toggle and running not in pressed:
            self._stop("")
        elif page.owner.finished:
            self._stop(f"{running.title}: done")
        elif now - self._ran_from >= running.limit_s:
            self._stop(f"Stopped after {running.limit_s:g} s")

    def _says(self, page: Controls) -> dict[str, Any]:
        running = self._running
        also = f"Also started: {', '.join(self._others.names)}" if self._others.names else ""
        if running is not None:
            does = (
                f"Press {running.button.name} to stop" if running.toggle else f"Let go of {running.button.name} to stop"
            )
            return self._state_of("running", f"{running.title}. {does}", also) | {"running": page.all.index(running)}
        plug = " and ".join(unplugged(control.button for control in page.all))
        held = next((c for c in page.all if c in self._down and c.button.connected()), None)
        if held is not None:
            return self._state_of("blocked", self._why_stopped, f"Let go of {held.button.name} first", also)
        if not any(control.button.connected() for control in page.all):
            return self._state_of("blocked", self._why_stopped, f"Plug in {plug}")
        says = self._why_stopped or "Ready: the buttons work now"
        return self._state_of("ready", says, f"Plug in {plug} for the rest" if plug else "", also)

    def _blocked(self, why: str) -> dict[str, Any]:
        assert self._up is not None
        self._release()
        # One held through this starts nothing afterwards.
        self._down, self._why_stopped = set(self._up.all), ""
        return self._state_of("blocked", why)

    def _state_of(self, phase: str, *says: str) -> dict[str, Any]:
        assert self._up is not None
        return {"page": self._up.page.id, "phase": phase, "message": ". ".join(each for each in says if each)}

    def _stop(self, why: str) -> None:
        self._running, self._why_stopped = None, why

    def _release(self) -> None:
        """Stop, and give the subsystems back to the robot's own commands."""
        self._running = None
        self._others.watch(False)
        if self._up is not None:
            if self._up.owner.is_scheduled():
                self._up.owner.release()
            self._up.owner.lost = False

    def _show(self, state: dict[str, Any]) -> None:
        text = json.dumps(state, ensure_ascii=False)
        if text != self._sent and self._state is not None:
            self._state.set(text)
            self._sent = text


_made: tuple[commands2.CommandScheduler, PageMotors] | None = None


def page_motors() -> PageMotors:
    """The scheduler's one :class:`PageMotors`. A test's new scheduler gets a new one."""
    global _made
    scheduler = commands2.CommandScheduler.get_instance()
    if _made is None or _made[0] is not scheduler:
        _made = (scheduler, PageMotors())
    return _made[1]


def _give_way() -> None:
    if _made is not None and _made[0] is commands2.CommandScheduler.get_instance():
        _made[1].give_way()


before_a_step.append(_give_way)
