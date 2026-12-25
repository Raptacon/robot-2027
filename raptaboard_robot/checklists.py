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
from dataclasses import dataclass, field
from typing import Any

from raptaboard_robot.checks import Check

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

MAX_LIMIT_S = 600.0
"""The longest time limit a step can have, seconds."""


class ChecklistError(ValueError):
    """A mistake in a checklist, with what to change."""


def _check_id(what: str, id: str) -> None:
    if not re.fullmatch(r"[a-z0-9][a-z0-9-]{0,63}", id):
        raise ChecklistError(f"{what} id {id!r} can only have small letters, digits and '-' (64 at most).")


@dataclass(frozen=True)
class Step:
    """One step. Made by :class:`Checklist`'s methods, not by hand.

    Attributes:
        id: Its short name, used once in its list.
        kind: ``confirm``, ``watch``, ``enter`` or ``list``.
        title: What to do, in a few words.
        shown: Everything the dashboard is told about it.
        check: How a ``watch`` step is decided.
        checklist: The list a ``list`` step runs.
    """

    id: str
    kind: str
    title: str
    shown: dict[str, Any] = field(repr=False)
    check: Check | None = field(default=None, repr=False)
    checklist: "Checklist | None" = field(default=None, repr=False)

    @property
    def verdict(self) -> str:
        """Who decides a ``watch`` step: ``robot``, ``operator`` or ``both``."""
        return self.shown.get("verdict", "robot")


class Checklist:
    """A list of steps.

    Args:
        id: A short name for topics and logs: small letters, digits and ``-``.
        title: Its name on the dashboard.
        when: When it's for: ``"match"``, ``"day"``, ``"repair"`` or ``"any"``.
        text: Shown before it starts.
        skip_reasons: This list's own reasons to skip a step, offered before :data:`SKIP_REASONS`.

    Attributes:
        steps: The steps so far.
    """

    def __init__(
        self, id: str, title: str, *, when: str = "any", text: str = "", skip_reasons: Iterable[str] = ()
    ) -> None:
        _check_id("Checklist", id)
        if not title.strip():
            raise ChecklistError(f"Checklist {id!r} needs a title.")
        if when not in WHEN:
            raise ChecklistError(f"Checklist {id!r}: when is one of {', '.join(WHEN)}, not {when!r}.")
        self.id = id
        self.title = title
        self.when = when
        self.text = text
        self.skip_reasons = self._reasons(id, skip_reasons, SKIP_REASONS)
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
        shown |= settings or {}
        if own := self._reasons(where, skip_reasons, ()):
            shown["skip_reasons"] = list(self._reasons(where, own, self.skip_reasons))
        self.steps.append(Step(id, kind, title, shown, check, checklist))

    def confirm(
        self, id: str, title: str, text: str = "", *, live: Iterable[str] = (), skip_reasons: Iterable[str] = ()
    ) -> None:
        """Add a step the operator looks at and passes or fails.

        Args:
            id: Its short name, used once in this list.
            title: What to do, in a few words.
            text: The full instructions.
            live: Topics to show beside it, such as ``["/Telemetry/Feeder/beamBroken"]``.
            skip_reasons: This step's own reasons to skip it, offered first.

        Raises:
            ChecklistError: If something here can't work.
        """
        self._add(id, "confirm", title, text, live, skip_reasons)

    def watch(
        self,
        id: str,
        title: str,
        check: Check,
        text: str = "",
        *,
        ask: str = "",
        verdict: str = "",
        limit_s: float | None = None,
        live: Iterable[str] = (),
        skip_reasons: Iterable[str] = (),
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
            limit_s: Fail after this long, seconds, not counting the wait for an answer.
                Left out, it waits.
            live: Topics to show beside it.
            skip_reasons: This step's own reasons to skip it, offered first.

        Raises:
            ChecklistError: If something here can't work.
        """
        where = f"{self.title}, step {id!r}"
        if not callable(check):
            raise ChecklistError(f"{where} needs a check, such as moved(...), not {check!r}.")
        verdict = verdict or ("both" if ask.strip() else "robot")
        if verdict not in ("robot", "operator", "both"):
            raise ChecklistError(f"{where}: verdict is robot, operator or both, not {verdict!r}.")
        if (verdict == "robot") == bool(ask.strip()):
            raise ChecklistError(f"{where}: verdict {verdict!r} {'has no' if ask.strip() else 'needs an'} ask.")
        settings: dict[str, Any] = {}
        if verdict != "robot":
            settings |= {"verdict": verdict, "ask": ask}
        if limit_s is not None:
            if not 0 < limit_s <= MAX_LIMIT_S:
                raise ChecklistError(f"{where}: limit_s is more than 0 and at most {MAX_LIMIT_S:g}, not {limit_s}.")
            settings["limit_s"] = limit_s
        self._add(id, "watch", title, text, live, skip_reasons, settings, check=check)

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
        skip_reasons: Iterable[str] = (),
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
            skip_reasons: This step's own reasons to skip it, offered first.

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
        self._add(id, "enter", title, text, live, skip_reasons, settings)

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

    def check(self) -> None:
        """Check what can only be checked once every step is there.

        Raises:
            ChecklistError: If a list has no steps, or two different lists share an id.
        """
        found: dict[str, Checklist] = {}
        for checklist in self.all_lists():
            if not checklist.steps:
                raise ChecklistError(f"Checklist {checklist.title!r} has no steps.")
            if found.setdefault(checklist.id, checklist) is not checklist:
                raise ChecklistError(f"Two different checklists have the id {checklist.id!r}.")

    def to_dict(self) -> dict[str, Any]:
        """The list as the dashboard gets it (raptaboard's ``schemas/checkout/list.schema.json``)."""
        shown: dict[str, Any] = {"id": self.id, "title": self.title, "when": self.when}
        if self.text:
            shown["text"] = self.text
        return shown | {"skip_reasons": list(self.skip_reasons), "steps": [step.shown for step in self.steps]}
