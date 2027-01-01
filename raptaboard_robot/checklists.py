"""
Checklists: what to check on the robot, one step at a time.

Make a :class:`Checklist` and add steps in order. A list can hold other
lists, so each subsystem has its own and "After match" is made of them. A
mistake, such as the same step id twice, is a :class:`ChecklistError` when the
code runs, so ``python -m robotpy test`` finds it.

This file only describes the lists. ``raptaboard_robot/checkout.py`` shows
them on the dashboard, and ``raptaboard_robot/checks.py`` has the checks.

Example:
    >>> from raptaboard_robot.checklists import Checklist
    >>> from raptaboard_robot.checks import beam_break
    >>> feeder = Checklist("feeder", "Feeder", when="repair")
    >>> feeder.watch("beam", "Block the beam", beam_break(lambda: False), ask="Does it show broken?")
    >>> after_match = Checklist("after-match", "After match", when="match")
    >>> after_match.enter("battery", "Battery's resting voltage", unit="V", low=0, high=15)
    >>> after_match.confirm("look", "Nothing loose or bent", "Walk round the robot.")
    >>> after_match.sublist(feeder)
    >>> [step.id for step in after_match.steps]
    ['battery', 'look', 'feeder']
"""

import re
from collections.abc import Iterable, Iterator
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING, Any

from raptaboard_robot.catalog import PageError
from raptaboard_robot.checks import Check, CheckWithReading, Reading
from raptaboard_robot.pages import Page
from raptaboard_robot.widgets import Widget, light, number

if TYPE_CHECKING:
    from commands2 import Command, Subsystem

    from raptaboard_robot.controls import ControllerButton

SKIP_REASONS = (
    "Not testable in current location",
    "Not enough time",
    "Checked by hand",
    "Part isn't installed",
    "Waiting for a repair",
    "Doesn't apply today",
)
"""The reasons offered on every step. The dashboard adds "Other…" itself."""

WHEN = ("match", "day", "repair", "any")
"""When a list is for, which groups the dashboard's menu."""

MOST_VERSION = 40
"""The most letters a list's version can have."""

MAX_LIMIT_S = 600.0
"""The longest time limit a step can have, seconds."""


READINGS = "/Raptaboard/Checklists/Readings"
"""Where what a check reads is published, under its list's id and its step's."""

MOST_CELLS = 24
"""The most grid cells a step's widgets can take, across or down."""

GRAPH_S = 30.0
"""The seconds a step's graph shows unless it has its own ``time_displayed``: this, or 15 s past the step's limit."""

GRAPH_KEPT_S = 300.0
"""The seconds a step's graph keeps to look back through while paused, unless it has its own ``history_kept``."""


class ChecklistError(ValueError):
    """A mistake in a checklist, with what to change."""


def _check_id(what: str, id: str) -> None:
    if not re.fullmatch(r"[a-z0-9][a-z0-9-]{0,63}", id):
        raise ChecklistError(f"{what} id {id!r} can only have small letters, digits and '-' (64 at most).")


def _for_a_step(widget: Widget, limit_s: float) -> Widget:
    """A step's graph with enough time on it to review the step; any other widget as it is."""
    if not isinstance(widget, Widget) or widget.kind != "Graph":
        return widget
    # The step at its longest, and time to answer after it. One that picks less than the step's limit gets the limit.
    shown = max(widget.settings.get("time_displayed") or max(GRAPH_S, limit_s + 15.0), limit_s)
    return replace(widget, settings={"history_kept": GRAPH_KEPT_S, **widget.settings, "time_displayed": shown})


def _reading_widget(reading: Reading, topic: str) -> Widget:
    """The widget a check brings: a light with its words, or a number."""
    if not reading.on:
        return number(topic, title=reading.title, unit=reading.unit or None, size=(2, 1), font_size=32.0)
    # Neither green nor red: whether broken is right depends on the step.
    return light(
        topic,
        title=reading.title,
        size=(2, 1),
        show_text=True,
        true_text=reading.on,
        false_text=reading.off,
        true_color="#FFB300",
        false_color="#424242",
        true_text_color="#000000",
        false_text_color="#FFFFFF",
        font_size=32.0,
    )


@dataclass(frozen=True)
class Moves:
    """What a ``run`` step moves, and the button that lets it.

    Attributes:
        command: Runs while the button is held.
        button: The controller button.
        toggle: One press turns it on and the next off, instead of holding.
        also_own: More subsystems to keep the robot's own commands off.
        idle: Runs while the button isn't held.
    """

    command: "Command"
    button: "ControllerButton"
    toggle: bool = False
    also_own: "tuple[Subsystem, ...]" = ()
    idle: "Command | None" = None

    def subsystems(self) -> "set[Subsystem]":
        """Everything the step owns while it's up."""
        idle = set() if self.idle is None else self.idle.get_requirements()
        return {*self.command.get_requirements(), *self.also_own, *idle}


@dataclass(frozen=True)
class Step:
    """One step. Made by :class:`Checklist`'s methods, not by hand.

    Attributes:
        id: Its short name, used once in its list.
        kind: ``confirm``, ``watch``, ``run``, ``enter`` or ``list``.
        title: What to do, in a few words.
        shown: Everything the dashboard is told about it.
        check: How a ``watch`` or ``run`` step is decided.
        checklist: The list a ``list`` step runs.
        page: The page that goes with it.
        moves: What a ``run`` step moves.
    """

    id: str
    kind: str
    title: str
    shown: dict[str, Any] = field(repr=False)
    check: Check | None = field(default=None, repr=False)
    checklist: "Checklist | None" = field(default=None, repr=False)
    page: Page | None = field(default=None, repr=False)
    moves: Moves | None = field(default=None, repr=False)

    @property
    def verdict(self) -> str:
        """Who decides a ``watch`` or ``run`` step: ``robot``, ``operator`` or ``both``."""
        return self.shown.get("verdict", "robot")

    @property
    def acknowledge(self) -> bool:
        """Whether a pass waits for the operator to go on."""
        return self.shown.get("acknowledge", False)

    @property
    def reading(self) -> Reading | None:
        """What its check reads, if it says."""
        return self.check.reading if isinstance(self.check, CheckWithReading) else None


class Checklist:
    """A list of steps.

    Args:
        id: A short name for topics and logs: small letters, digits and ``-``.
        title: Its name on the dashboard.
        when: When it's for: ``"match"``, ``"day"``, ``"repair"`` or ``"any"``.
        text: Shown before it starts.
        skip_reasons: This list's own reasons to skip a step, offered before :data:`SKIP_REASONS`.
        page: A page that goes with every step that has none of its own.
        version: Your own name for this version of the list, such as ``"3"`` or ``"2027-01-09"``. Shown before it
            starts and in its reports. Change it when operators should know that the steps or limits changed. A
            list inside this one has its own. In case you forget, raptaboard shows a fingerprint of the list with
            it, and the code's commit.

    Attributes:
        steps: The steps so far.
    """

    def __init__(
        self,
        id: str,
        title: str,
        *,
        when: str = "any",
        text: str = "",
        skip_reasons: Iterable[str] = (),
        page: Page | None = None,
        version: str = "",
    ) -> None:
        _check_id("Checklist", id)
        if not title.strip():
            raise ChecklistError(f"Checklist {id!r} needs a title.")
        if when not in WHEN:
            raise ChecklistError(f"Checklist {id!r}: when is one of {', '.join(WHEN)}, not {when!r}.")
        if not isinstance(version, str) or len(version) > MOST_VERSION:
            raise ChecklistError(
                f"Checklist {id!r}: version is text of at most {MOST_VERSION} letters, not {version!r}."
            )
        self.id = id
        self.title = title
        self.version = version.strip()
        self.when = when
        self.text = text
        self.skip_reasons = self._reasons(id, skip_reasons, SKIP_REASONS)
        self.page = page
        self.steps: list[Step] = []

    @staticmethod
    def _reasons(where: str, own: Iterable[str], after: Iterable[str]) -> tuple[str, ...]:
        if isinstance(own, str):
            raise ChecklistError(f"{where}: skip_reasons is a list, such as [{own!r}].")
        reasons = tuple(dict.fromkeys([*own, *after]))
        for reason in reasons:
            if not reason.strip() or len(reason) > 80:
                raise ChecklistError(f"{where}: a skip reason needs 1 to 80 letters, not {reason!r}.")
        return reasons

    @staticmethod
    def _placed(where: str, widgets: Iterable[Widget], limit_s: float) -> list[dict[str, Any]]:
        """The step's widgets as a layout file has them, placed as on a page.

        A graph never shows less than the step's time limit, so there's all of it to go over at the end.
        """
        if isinstance(widgets, Widget):
            raise ChecklistError(f"{where}: widgets is a list, such as [light(...)].")
        page = Page("step", "Widgets")
        try:
            page.row(*(_for_a_step(widget, limit_s) for widget in widgets))
        except PageError as error:
            raise ChecklistError(f"{where}: {error}") from error
        for widget, at in page.placed:
            if any(at[i] + widget.page_size()[i] > MOST_CELLS for i in (0, 1)):
                raise ChecklistError(f"{where}: {widget.title!r} is outside the {MOST_CELLS} by {MOST_CELLS} cells.")
        return page.tabs()[0]["grid_layout"]["containers"]

    def _add(
        self,
        id: str,
        kind: str,
        title: str,
        text: str,
        live: Iterable[str],
        skip_reasons: Iterable[str],
        settings: dict[str, Any] | None = None,
        check: Check | None = None,
        checklist: "Checklist | None" = None,
        widgets: Iterable[Widget] = (),
        page: Page | None = None,
        moves: Moves | None = None,
    ) -> None:
        where = f"{self.title}, step {id!r}"
        _check_id(f"{self.title}: step", id)
        if any(step.id == id for step in self.steps):
            raise ChecklistError(f"{where}: this list already has a step with that id.")
        if not title.strip():
            raise ChecklistError(f"{where} needs a title.")
        if isinstance(live, str):
            raise ChecklistError(f"{where}: live is a list of topics, such as [{live!r}].")
        shown: dict[str, Any] = {"id": id, "kind": kind, "title": title}
        if text:
            shown["text"] = text
        if topics := list(live):
            if wrong := [topic for topic in topics if not topic.startswith("/")]:
                raise ChecklistError(f"{where}: live topic {wrong[0]!r} has to start with '/'.")
            shown["live"] = topics
        if placed := self._placed(where, widgets, (settings or {}).get("limit_s", 0.0)):
            shown["widgets"] = placed
        if page is not None:
            shown["page"] = page.id
        shown |= settings or {}
        if own := self._reasons(where, skip_reasons, ()):
            shown["skip_reasons"] = list(self._reasons(where, own, self.skip_reasons))
        self.steps.append(Step(id, kind, title, shown, check, checklist, page, moves))

    def confirm(
        self,
        id: str,
        title: str,
        text: str = "",
        *,
        live: Iterable[str] = (),
        widgets: Iterable[Widget] = (),
        skip_reasons: Iterable[str] = (),
        page: Page | None = None,
    ) -> None:
        """Add a step the operator looks at and passes or fails.

        Args:
            id: Its short name, used once in this list.
            title: What to do, in a few words.
            text: The full instructions.
            live: Topics to show beside it, such as ``["/Telemetry/Feeder/beamBroken"]``.
            widgets: Widgets to show with it, such as ``[graph("/Telemetry/Arm/angle_rad")]``, side by
                side unless made with ``at``. They're for looking at: they take no taps.
            skip_reasons: This step's own reasons to skip it, offered first.
            page: A page that goes with it, for controls or more room. The step gets a button that opens it.

        Raises:
            ChecklistError: If something here can't work.
        """
        self._add(id, "confirm", title, text, live, skip_reasons, widgets=widgets, page=page)

    def watch(
        self,
        id: str,
        title: str,
        check: Check,
        text: str = "",
        *,
        ask: str = "",
        verdict: str = "",
        acknowledge: bool | None = None,
        limit_s: float | None = None,
        live: Iterable[str] = (),
        widgets: Iterable[Widget] | None = None,
        skip_reasons: Iterable[str] = (),
        page: Page | None = None,
    ) -> None:
        """Add a step the robot watches for, such as a beam being blocked.

        Args:
            id: Its short name, used once in this list.
            title: What to do, in a few words.
            check: How the robot decides, from ``raptaboard_robot/checks.py``.
            text: The full instructions.
            ask: A question for the operator too: the step passes only if the
                robot's check passes and they say yes.
            verdict: Left out, ``"both"`` with a question and ``"robot"`` without.
                ``"operator"`` asks once the check is finished, whatever it found.
            acknowledge: Whether a step that passed waits for the operator to tap Next, so they see that
                it passed and can finish what they're doing. False goes on by itself. Left out, every
                check waits but :func:`seen`. When saying yes to ``ask`` is the last thing the step
                needed, that tap is enough and there's no Next.
            limit_s: Fail after this long, seconds, not counting the wait for an answer.
                Left out, it waits.
            live: Topics to show beside it.
            widgets: Widgets to show with it, for looking at. Left out, the check's own: a
                light for a beam or a switch, a number for how far it moved. ``[]`` shows none.
            skip_reasons: This step's own reasons to skip it, offered first.
            page: A page that goes with it, for controls or more room. The step gets a button that opens it.

        Raises:
            ChecklistError: If something here can't work.
        """
        where = f"{self.title}, step {id!r}"
        if not callable(check):
            raise ChecklistError(f"{where} needs a check, such as moved(...), not {check!r}.")
        settings, widgets = self._decided(where, id, check, ask, verdict, acknowledge, limit_s, widgets)
        self._add(id, "watch", title, text, live, skip_reasons, settings, check=check, widgets=widgets, page=page)

    def _decided(
        self,
        where: str,
        id: str,
        check: Check | None,
        ask: str,
        verdict: str,
        acknowledge: bool | None,
        limit_s: float | None,
        widgets: Iterable[Widget] | None,
    ) -> tuple[dict[str, Any], Iterable[Widget]]:
        """The settings for who decides a step, and the widgets to show with it."""
        verdict = verdict or ("robot" if not ask.strip() else "operator" if check is None else "both")
        if verdict not in ("robot", "operator", "both"):
            raise ChecklistError(f"{where}: verdict is robot, operator or both, not {verdict!r}.")
        if (verdict == "robot") == bool(ask.strip()):
            raise ChecklistError(f"{where}: verdict {verdict!r} {'has no' if ask.strip() else 'needs an'} ask.")
        reading = check.reading if isinstance(check, CheckWithReading) else None
        if acknowledge is None:
            # Going on at once would take away the light or the number before they've seen it.
            acknowledge = reading is not None
        settings: dict[str, Any] = {}
        if verdict != "robot":
            settings |= {"verdict": verdict, "ask": ask}
        if acknowledge:
            settings["acknowledge"] = True
        if limit_s is not None:
            if not 0 < limit_s <= MAX_LIMIT_S:
                raise ChecklistError(f"{where}: limit_s is more than 0 and at most {MAX_LIMIT_S:g}, not {limit_s}.")
            settings["limit_s"] = limit_s
        if widgets is None:
            widgets = [] if reading is None else [_reading_widget(reading, f"{READINGS}/{self.id}/{id}")]
        return settings, widgets

    def run(
        self,
        id: str,
        title: str,
        command: "Command",
        text: str = "",
        *,
        button: "ControllerButton",
        limit_s: float,
        check: Check | None = None,
        toggle: bool = False,
        also_own: "Iterable[Subsystem]" = (),
        idle: "Command | None" = None,
        ask: str = "",
        verdict: str = "",
        acknowledge: bool | None = None,
        live: Iterable[str] = (),
        widgets: Iterable[Widget] | None = None,
        skip_reasons: Iterable[str] = (),
        page: Page | None = None,
    ) -> None:
        """Add a step that runs motors while a person holds a controller button.

        The motors run only while the robot is enabled in Utility mode with no
        FMS, and stop when the button is let go, the check has decided, or the
        time is up. **Ending the command must stop the motors.**

        With an ``ask``, they run on after the check has passed, for as long as
        the button is held, so there's time to look. Letting go brings the answers.

        While the step is up it owns the command's subsystems: their default
        commands and normal buttons do nothing. Other subsystems' buttons still
        work, so add those to ``also_own`` or let their buttons work only in Teleop.

        Args:
            id: Its short name, used once in this list.
            title: What to do, in a few words.
            command: What to run, such as ``shooter.spin_at(2000)``. Make it for this step only,
                with its subsystem as a requirement, as usual.
            text: The full instructions.
            button: The button to hold, from :func:`~raptaboard_robot.controls.controller_button`.
            limit_s: The most seconds it may run at a time. Running out before the check has passed
                fails the step. With an ``ask``, leave time to look as well.
            check: How the robot decides, looking only while the motors run. Left out, the
                operator decides once they've let go, so it needs ``ask``.
            toggle: One press turns the motors on and the next off, for when a person can't hold
                the button and do the step too. Disabling the robot turns it off as well.
            also_own: More subsystems to keep the robot's own commands off, such as the
                drivetrain, so the sticks don't drive.
            idle: Runs while the button isn't held. An arm needs one that holds it up, as its
                default command is off.
            ask: A question for the operator. It shows while they hold the button, so they know what to
                look at, and is answered once they've let go.
            verdict: As for :meth:`watch`.
            acknowledge: As for :meth:`watch`.
            live: Topics to show beside it.
            widgets: Widgets to show with it. Left out, the check's own.
            skip_reasons: This step's own reasons to skip it, offered first.
            page: A page that goes with it.

        Raises:
            ChecklistError: If something here can't work.
        """
        where = f"{self.title}, step {id!r}"
        if check is None and (not ask.strip() or verdict not in ("", "operator")):
            raise ChecklistError(f"{where} needs a check, or an ask for the operator to decide.")
        if check is not None and not callable(check):
            raise ChecklistError(f"{where} needs a check, such as within(...), not {check!r}.")
        moves = Moves(command, button, toggle, tuple(also_own), idle)
        if not command.get_requirements():
            raise ChecklistError(f"{where}: its command has no subsystem, so nothing would keep other commands off it.")
        settings, widgets = self._decided(where, id, check, ask, verdict, acknowledge, limit_s, widgets)
        settings["control"] = "toggle" if toggle else "hold"
        settings["controller"] = button.to_dict()
        self._add(
            id, "run", title, text, live, skip_reasons, settings, check=check, widgets=widgets, page=page, moves=moves
        )

    def enter(
        self,
        id: str,
        title: str,
        text: str = "",
        *,
        unit: str = "",
        low: float | None = None,
        high: float | None = None,
        choices: Iterable[str] = (),
        words: bool = False,
        live: Iterable[str] = (),
        widgets: Iterable[Widget] = (),
        skip_reasons: Iterable[str] = (),
        page: Page | None = None,
    ) -> None:
        """Add a step where the operator enters a number, or picks one of ``choices``.

        Args:
            id: Its short name, used once in this list.
            title: What to enter, in a few words.
            text: The full instructions.
            unit: The number's units.
            low: The smallest number that makes sense. Smaller ones aren't taken.
            high: The largest number that makes sense.
            choices: Things to pick from, instead of a number.
            words: Take any text, instead of a number.
            live: Topics to show beside it.
            widgets: Widgets to show with it, such as ``[graph("/Telemetry/Arm/angle_rad")]``, side by
                side unless made with ``at``. They're for looking at: they take no taps.
            skip_reasons: This step's own reasons to skip it, offered first.
            page: A page that goes with it, for controls or more room. The step gets a button that opens it.

        Raises:
            ChecklistError: If something here can't work.
        """
        where = f"{self.title}, step {id!r}"
        if isinstance(choices, str):
            raise ChecklistError(f"{where}: choices is a list, such as [{choices!r}].")
        picks = list(choices)
        numeric = {"unit": unit or None, "min": low, "max": high}
        settings = {key: value for key, value in numeric.items() if value is not None}
        if (picks or words) and settings:
            raise ChecklistError(f"{where}: unit, low and high are only for a number.")
        if picks and words:
            raise ChecklistError(f"{where}: use choices or words, not both.")
        if len(set(picks)) != len(picks):
            raise ChecklistError(f"{where}: the same choice is there twice.")
        if low is not None and high is not None and low > high:
            raise ChecklistError(f"{where}: low ({low:g}) is above high ({high:g}).")
        settings["value"] = "choice" if picks else "text" if words else "number"
        if picks:
            settings["choices"] = picks
        self._add(id, "enter", title, text, live, skip_reasons, settings, widgets=widgets, page=page)

    def sublist(
        self, checklist: "Checklist", *, id: str = "", title: str = "", text: str = "", skip_reasons: Iterable[str] = ()
    ) -> None:
        """Add another whole list as a step. The run comes back here when it's done.

        The run stops here before the list's first step, and shows what the
        list is for: the operator starts it, or skips all of it.

        Args:
            checklist: The list to run.
            id: Its short name here. Left out, the list's own id.
            title: Left out, the list's own title.
            text: Shown before it starts. Left out, the list's own text.
            skip_reasons: Reasons to skip all of it, offered before the list's own.

        Raises:
            ChecklistError: If the list is already here, or would contain itself.
        """
        if any(step.checklist is checklist for step in self.steps):
            raise ChecklistError(f"{self.title} already has the list {checklist.title!r}.")
        if self in checklist.all_lists():
            raise ChecklistError(f"{checklist.title!r} can't go in {self.title!r}: a list would contain itself.")
        id, title, text = id or checklist.id, title or checklist.title, text or checklist.text
        theirs = [reason for reason in checklist.skip_reasons if reason not in SKIP_REASONS]
        reasons = self._reasons(f"{self.title}, step {id!r}", skip_reasons, theirs)
        self._add(id, "list", title, text, (), reasons, {"list": checklist.id}, checklist=checklist)

    def all_lists(self) -> "Iterator[Checklist]":
        """This list and every list in it, at any depth."""
        yield self
        for step in self.steps:
            if step.checklist is not None:
                yield from step.checklist.all_lists()

    def pages(self) -> "Iterator[Page]":
        """Every page that goes with this list, a list in it, or one of their steps."""
        for checklist in self.all_lists():
            for page in (checklist.page, *(step.page for step in checklist.steps)):
                if page is not None:
                    yield page

    def check(self) -> None:
        """Check what can only be checked once every step is there.

        Raises:
            ChecklistError: If a list has no steps, a page has no widgets, or two different
                lists or pages share an id.
        """
        found: dict[str, Checklist] = {}
        for checklist in self.all_lists():
            if not checklist.steps:
                raise ChecklistError(f"Checklist {checklist.title!r} has no steps.")
            if found.setdefault(checklist.id, checklist) is not checklist:
                raise ChecklistError(f"Two different checklists have the id {checklist.id!r}.")
        pages: dict[str, Page] = {}
        for page in self.pages():
            if not page.placed:
                raise ChecklistError(f"{self.title}: the page {page.title!r} has no widgets.")
            if pages.setdefault(page.id, page) is not page:
                raise ChecklistError(f"{self.title}: two different pages have the id {page.id!r}. Make it once.")

    def to_dict(self) -> dict[str, Any]:
        """The list as the dashboard gets it (raptaboard's ``schemas/checkout/list.schema.json``)."""
        shown: dict[str, Any] = {"id": self.id, "title": self.title, "when": self.when}
        if self.text:
            shown["text"] = self.text
        if self.page is not None:
            shown["page"] = self.page.id
        if self.version:
            shown["version"] = self.version
        return shown | {"skip_reasons": list(self.skip_reasons), "steps": [step.shown for step in self.steps]}
