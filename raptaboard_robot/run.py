"""
The rules of going through a checklist: which step is next, which answers count, and what gets logged.

You don't need this file to write a checklist. :class:`Run` is what
``raptaboard_robot/checkout.py`` puts on the dashboard. It's kept apart from
WPILib and NetworkTables so the rules can be tested alone, with made-up
sensors and times.

A checklist's lists inside lists are laid out as one row of steps
(:func:`places`), so "the next step" is just the next one in the row. A list
inside is a stop of its own, just before its steps: the operator reads what it
is, and starts it or skips all of it. What
has happened so far is plain data (:meth:`Run.save`), so a run can be kept in
a file and carried on after a restart.

Example:
    >>> from raptaboard_robot.checklists import Checklist
    >>> look = Checklist("look", "Look round")
    >>> look.confirm("bumpers", "Bumpers are tight")
    >>> run = Run(look, number=1, by="Sam", now=0.0)
    >>> run.answer({"action": "pass", "run": 1, "path": ["look"], "step": "bumpers", "try": 1}, now=4.0)
    >>> run.state()["result"], run.results
    ('pass', [{'path': ['look'], 'step': 'bumpers', 'try': 1, 'result': 'pass', 'seconds': 4.0, 'by': 'Sam'}])
"""

import logging
from dataclasses import dataclass
from typing import Any

from raptaboard_robot.checklists import Checklist, Step
from raptaboard_robot.checks import Ask, Found, Look, Watching

NOTES_LENGTH = 200
"""The most letters the notes about a run can have."""

NAME_LENGTH = 64
"""The most letters a name can have."""


class Refused(Exception):
    """A request that doesn't count. Its text tells the operator why."""


@dataclass(frozen=True)
class Hands:
    """What a ``run`` step is told each loop.

    Attributes:
        pressed: The step's button is down.
        blocked: Why its motors can't run now. Empty when they can.
        stopped: Something else ended its command since the last loop.
        also: Other commands that started while its motors ran.
    """

    pressed: bool = False
    blocked: str = ""
    stopped: bool = False
    also: tuple[str, ...] = ()


@dataclass(frozen=True)
class Place:
    """One step in the row of all steps.

    Attributes:
        path: The ids of the lists it's in, the outermost first.
        step: The step.
        parents: The ``list`` steps that led to it, the outermost first.
    """

    path: tuple[str, ...]
    step: Step
    parents: tuple[Step, ...] = ()


def places(checklist: Checklist, path: tuple[str, ...] = (), parents: tuple[Step, ...] = ()) -> list[Place]:
    """Every step to do, in order, going into the lists inside.

    Args:
        checklist: The list to lay out.

    Returns:
        The steps. A ``list`` step comes first, and then the steps in it.
    """
    path = (*path, checklist.id)
    row: list[Place] = []
    for step in checklist.steps:
        row.append(Place(path, step, parents))
        if step.checklist is not None:
            row += places(step.checklist, path, (*parents, step))
    return row


def _list_at(checklist: Checklist, path: tuple[str, ...]) -> Checklist:
    for id in path[1:]:
        checklist = next(s.checklist for s in checklist.steps if s.checklist is not None and s.checklist.id == id)
    return checklist


class Run:
    """One time through a checklist.

    Args:
        checklist: The list to go through.
        number: This run's number, one more than the last run's.
        by: Who is doing it. Can be empty.
        event: Where it is, such as ``"Utah Regional"``. Can be empty.
        match: The match it goes with, such as ``"Q42"``. Can be empty.
        notes: Anything to know about the whole run. Can be empty.
        now: The time, seconds.

    Attributes:
        results: Every result so far, as the dashboard gets them. A step tried twice has two.
        phase: ``waiting``, ``judging``, ``failed`` or ``finished``. A ``run`` step has ``blocked``, ``ready``
            and ``running`` instead of ``waiting``.
        message: What the operator should do now.
    """

    def __init__(
        self,
        checklist: Checklist,
        *,
        number: int,
        by: str = "",
        event: str = "",
        match: str = "",
        notes: str = "",
        now: float,
    ) -> None:
        checklist.check()
        self.checklist = checklist
        self.number = number
        self.by = by
        self.event, self.match, self.notes = event, match, notes
        self.results: list[dict[str, Any]] = []
        self.phase = "waiting"
        self.message = ""
        self._row = places(checklist)
        self._at = 0
        self._note = ""
        self._overall = ""
        self._start_step(now)

    # Where the run is

    @property
    def place(self) -> Place:
        """The step it's at, or the last one when it's finished."""
        return self._row[self._at]

    @property
    def tries(self) -> int:
        """Which try of this step it is, from 1."""
        done = self._count(self.place.path, self.place.step.id)
        return done if self.phase in ("failed", "finished") and done else done + 1

    def _count(self, path: tuple[str, ...], step: str) -> int:
        return sum(r["path"] == list(path) and r["step"] == step for r in self.results)

    def _last(self, path: tuple[str, ...], step: str) -> dict[str, Any] | None:
        return next((r for r in reversed(self.results) if r["path"] == list(path) and r["step"] == step), None)

    @property
    def moving(self) -> bool:
        """Whether the step's motors may run now."""
        return self.phase == "running"

    @property
    def waits_for_next(self) -> bool:
        """Whether the step has passed and only waits for the operator to go on: there's no question left."""
        if self.phase != "judging" or self._found is None or not self.place.step.acknowledge:
            return False
        return self.place.step.verdict == "robot" or self._answered

    def state(self) -> dict[str, Any]:
        """The run as the dashboard gets it (raptaboard's ``schemas/checkout/state.schema.json``)."""
        shown: dict[str, Any] = {
            "run": self.number,
            "path": list(self.place.path),
            "step": self.place.step.id,
            "try": self.tries,
            "phase": self.phase,
        }
        if self.waits_for_next:
            shown["passed"] = True
        if self.message:
            shown["message"] = self.message
        if self._overall:
            shown["result"] = self._overall
        about = {"event": self.event, "match": self.match, "notes": self.notes}
        shown |= {name: text for name, text in about.items() if text}
        return shown | {"results": list(self.results)}

    # Keeping it

    def save(self) -> dict[str, Any]:
        """Everything needed to carry on with this run later, as plain data for a JSON file."""
        return {
            "run": self.number,
            "list": self.checklist.id,
            "by": self.by,
            "event": self.event,
            "match": self.match,
            "notes": self.notes,
            "path": list(self.place.path),
            "step": self.place.step.id,
            "phase": self.phase,
            "result": self._overall,
            "note": self._note,
            "results": [dict(result) for result in self.results],
        }

    @classmethod
    def load(cls, saved: dict[str, Any], checklist: Checklist, *, now: float) -> "Run":
        """Carry on with a saved run. A step that was being watched starts watching again.

        Args:
            saved: What :meth:`save` gave.
            checklist: The same list.
            now: The time, seconds.

        Raises:
            ChecklistError: If the list isn't right.
            KeyError: If it no longer has the step the run was at.
        """
        about = {name: saved[name] for name in ("by", "event", "match", "notes")}
        run = cls(checklist, number=saved["run"], **about, now=now)
        where = (tuple(saved["path"]), saved["step"])
        spots = [i for i, place in enumerate(run._row) if (place.path, place.step.id) == where]
        if saved["list"] != checklist.id or not spots:
            raise KeyError(f"{checklist.title!r} no longer has the step {saved['step']!r}")
        run._at = spots[0]
        run.results = [dict(result) for result in saved["results"]]
        if saved["phase"] in ("failed", "finished"):
            run._rest(saved["phase"])
        else:
            run._start_step(now)
        run._note, run._overall = saved["note"], saved["result"]
        return run

    # Moving through the steps

    def _start_step(self, now: float) -> None:
        self.phase, self.message = "waiting", ""
        self._began, self._waited, self._looked = now, 0.0, now
        self._watching: Watching | None = None
        self._found: Found | None = None
        self._answered = False
        self._just_answered = False
        self._note = ""
        step = self.place.step
        # A button that's already down doesn't start a motor: it has to be let go first.
        self._armed = self._on = self._was_pressed = False
        self._why_stopped = ""
        self._seen: Found | None = None
        if step.moves is not None:
            self.phase = "blocked"
        elif step.check is not None:
            self._watching = step.check(Look(now))
            self._ask_check(None)

    def _rest(self, phase: str, message: str = "") -> None:
        """Stop watching: there's nothing to do until the operator says so."""
        self._watching = None
        self.phase, self.message = phase, message

    def update(self, now: float, hands: Hands | None = None) -> None:
        """Look at the step's check. Call this every loop.

        Args:
            now: The time, seconds.
            hands: For a ``run`` step, its button and whether its motors can run. Without it they can't.
        """
        if self.place.step.moves is not None:
            self._looked = now
            if self.phase in ("blocked", "ready", "running"):
                self._run_motors(now, hands or Hands(blocked="The robot can't run motors now"))
            return
        if self._watching is None:
            self._looked = now
            return
        # Waiting for an answer doesn't use up the step's time.
        if self.phase == "waiting":
            self._waited += now - self._looked
        self._looked = now
        limit = self.place.step.shown.get("limit_s")
        last = limit is not None and self._waited >= limit and self.phase == "waiting"
        self._ask_check(Look(now, self._answered, last))
        if last and self._watching is not None and self.phase == "waiting":
            self._decide(Found(False, reason=f"Took longer than {limit:g} s"), now)

    def _run_motors(self, now: float, hands: Hands) -> None:
        """One loop of a ``run`` step that isn't decided yet."""
        here, moves = self.place, self.place.step.moves
        assert moves is not None
        button, press = moves.button.name, "Press" if moves.toggle else "Hold"
        if hands.blocked or hands.stopped:
            if self.moving and self._seen is not None:
                self._ask_about(self._seen)
                return
            if hands.stopped and self.phase == "running":
                self._why_stopped = "Something else stopped it. "
            self._watching = None
            self._armed = self._on = False
            self.phase, self.message = "blocked", hands.blocked
            if hands.blocked:
                self._why_stopped = ""
                return
        if not self._armed:
            self._was_pressed = hands.pressed
            self._armed = not hands.pressed
            if hands.pressed:
                self.phase, self.message = "blocked", f"{self._why_stopped}Let go of {button} first"
                return
        if not moves.toggle:
            self._on = hands.pressed
        elif hands.pressed and not self._was_pressed:
            self._on = not self._on
        self._was_pressed = hands.pressed
        also = f"\nAlso started: {', '.join(hands.also)}" if hands.also else ""

        if self._on and self.phase != "running":
            self.phase, self._ran_from, self._why_stopped = "running", now, ""
            self._start_check(now)
        elif self.phase == "running" and not self._on:
            if self.place.step.check is None:
                self._seen = Found(True, f"ran for {now - self._ran_from:.1f} s")
            if self._seen is not None:
                self._ask_about(self._seen)
                return
            self._watching = None
            self.phase, self._why_stopped = "ready", "Stopped before it was done. "
        elif self.phase == "running":
            self._check_while_running(now)
        if self.place is not here:
            return  # It passed, and the next step is up already.
        if self.phase == "running":
            self.message = self._while_running(button, moves.toggle) + also
        elif self.phase in ("blocked", "ready"):
            self.phase, self.message = "ready", f"{self._why_stopped}{press} {button} to start{also}"

    def _while_running(self, button: str, toggle: bool) -> str:
        """What to tell the operator while the motors run."""
        if self._seen is None and self.place.step.check is not None:
            keep = f"Press {button} to stop" if toggle else f"Keep holding {button}"
            return f"{keep}. {self._check_says}".rstrip(". ")
        # Their turn: the question now, so they know what to look at, and the answer once it has stopped.
        found = f"The robot saw {self._seen.measured}. " if self._seen is not None and self._seen.measured else ""
        keep = "Leave it running" if toggle else f"Keep holding {button}"
        answer = f"Press {button} to stop it and answer" if toggle else "Let go to answer"
        return f"{found}{keep} and look:\n{self.place.step.shown['ask']}\n{answer}"

    def _ask_about(self, found: Found) -> None:
        """Stop the motors, and ask the operator about what they saw."""
        self._watching, self._found = None, found
        self.phase, self.message = "judging", found.measured

    def _start_check(self, now: float) -> None:
        self._check_says, self._seen = "", None
        check = self.place.step.check
        if check is not None:
            self._watching = check(Look(now))
            self._look_while_running(None)

    def _check_while_running(self, now: float) -> None:
        here = self.place
        last = now - self._ran_from >= self.place.step.shown["limit_s"]
        if self._watching is not None:
            # The question is answered once the motors have stopped, so a check that asks is told yes.
            self._look_while_running(Look(now, True, last))
        if last and self.place is here and self.phase == "running":
            limit = f"{self.place.step.shown['limit_s']:g} s"
            if self.place.step.check is None or self._seen is not None:
                self._ask_about(self._seen or Found(True, f"ran for {limit}"))
            else:
                self._watching = None
                self._decide(Found(False, reason=f"Took longer than {limit}"), now)

    def _look_while_running(self, look: Look | None) -> None:
        here = self.place
        self._ask_check(look)
        if self.place is here and self._watching is not None:
            self._check_says, self.phase = self.message, "running"

    def _ask_check(self, look: Look | None) -> None:
        """One loop of the check: from its start when there's no look yet."""
        watching = self._watching
        if watching is None:
            return
        try:
            said = next(watching) if look is None else watching.send(look)
        except StopIteration as done:
            self._watching = None
            self._decide(done.value, self._looked)
            return
        except Exception as error:
            # A mistake in a check must not stop the robot's code.
            logging.exception("The check of step %r failed to run", self.place.step.id)
            self._watching = None
            self._decide(Found(False, reason=f"The check has a mistake: {error}"), self._looked)
            return
        self._just_answered = False
        if not isinstance(said, Ask):
            self.phase, self.message = "waiting", said
        elif self.place.step.verdict == "robot":
            self._answered = True
        elif not self._answered:
            self.phase, self.message = "judging", said.message

    def _decide(self, found: Found, now: float) -> None:
        """The robot's check is finished: ask the operator too, or that's the result."""
        verdict = self.place.step.verdict
        if self.moving and (verdict == "operator" or (verdict == "both" and found.passed)):
            # The robot is content, and the operator has yet to look: the motors run on until they let go.
            self._watching, self._seen = None, found
            return
        done = verdict == "robot" or self._answered
        if found.passed and done and self.place.step.acknowledge and not self._just_answered:
            # The robot is content. The operator looks, or finishes turning, and goes on.
            self._watching, self._found = None, found
            self.phase, self.message = "judging", found.measured
        elif verdict == "robot" or (verdict == "both" and not found.passed):
            # They may have said yes before the check failed.
            self._finish_step(found.passed, now, found, operator=True if self._answered else None)
        elif self._answered:
            self._finish_step(True, now, found, operator=True)
        else:
            self._watching, self._found = None, found
            self.phase, self.message = "judging", found.measured

    def _finish_step(
        self, passed: bool, now: float, found: Found | None = None, operator: bool | None = None, **more: Any
    ) -> None:
        if found is not None:
            more = {"measured": self._measured(found), "reason": found.reason} | more
            if self.place.step.verdict == "both":
                more["robot"] = "pass" if found.passed else "fail"
        if operator is not None and self.place.step.verdict == "both":
            more["operator"] = "pass" if operator else "fail"
        if found is None and operator is False and self.place.step.verdict == "both":
            # Asked in the middle of the check, which was fine until then.
            more["robot"] = "pass"
        if passed:
            more.pop("reason", None)
        elif operator is False:
            no = "The operator said it doesn't work" if self.waits_for_next else "The operator said no"
            more["reason"] = no
        self._log(self.place.path, self.place.step, "pass" if passed else "fail", now, **more)
        if passed:
            self._go_on(now)
        else:
            self._rest("failed", more.get("reason", ""))

    def _measured(self, found: Found) -> str:
        """What the check found, and what it read when the operator went on, if that's different by then."""
        step = self.place.step
        if not self.waits_for_next or step.reading is None:
            return found.measured
        try:
            at_end = step.reading.amount()
        except Exception:
            return found.measured  # It worked when the check looked.
        if not at_end or f" {at_end} " in f" {found.measured} ":
            return found.measured
        return f"{found.measured}, {at_end} at the end"

    def _log(self, path: tuple[str, ...], step: Step, result: str, now: float, **more: Any) -> None:
        entry: dict[str, Any] = {
            "path": list(path),
            "step": step.id,
            "try": self._count(path, step.id) + 1,
            "result": result,
        }
        if step.checklist is None:
            entry["seconds"] = round(now - self._began, 1)
            more["note"] = self._note
            self._note = ""
        entry |= {key: value for key, value in more.items() if value not in ("", None)}
        if self.by:
            entry["by"] = self.by
        self.results.append(entry)

    def _go_on(self, now: float) -> None:
        """To the next step, closing every list that ends here."""
        self._pass_by(self.place, now)

    def _leave(self, here: Place, to: int, now: float) -> None:
        after = self._row[to].parents if to < len(self._row) else ()
        staying = 0
        while staying < min(len(after), len(here.parents)) and after[staying] is here.parents[staying]:
            staying += 1
        for depth in reversed(range(staying, len(here.parents))):
            result = self._list_result(here.path[: depth + 2])
            reason = {"skip": "Some steps were skipped", "stopped": "Some steps were stopped"}.get(result, "")
            self._log(here.path[: depth + 1], here.parents[depth], result, now, reason=reason)
        if to < len(self._row):
            self._at = to
            self._start_step(now)
        else:
            self._overall = self._list_result(here.path[:1])
            self._rest("finished")

    def _list_result(self, path: tuple[str, ...]) -> str:
        """A list's result from its steps' last tries: the worst of them."""
        found = self._last_results(path)
        return next(kind for kind in ("stopped", "fail", "skip", "pass") if kind in found)

    def _last_results(self, path: tuple[str, ...]) -> set[str]:
        """How the steps of a list ended. Skipping the rest of a list in it doesn't hide what failed there before."""
        found = set()
        for step in _list_at(self.checklist, path).steps:
            result = self._last(path, step.id)
            found.add(result["result"] if result else "skip")
            if step.checklist is not None and result and result["result"] == "skip":
                found |= self._last_results((*path, step.checklist.id))
        return found

    # What the operator does

    def answer(self, request: dict[str, Any], *, now: float) -> None:
        """Do what the operator asked (raptaboard's ``schemas/checkout/request.schema.json``).

        Args:
            request: What the dashboard sent.
            now: The time, seconds.

        Raises:
            Refused: If it doesn't count now, with why.
        """
        action = request.get("action")
        if self.phase == "finished" or request.get("run") != self.number:
            raise Refused("That run is over")
        if action == "end":
            self._name(request)
            self.stop(str(request.get("reason") or "Ended early"), now)
            return
        whole_list = self._skipped_list(request) if action == "skip" else None
        if whole_list is None:
            where = [request.get("path"), request.get("step"), request.get("try")]
            if where != [list(self.place.path), self.place.step.id, self.tries]:
                raise Refused("That was for an earlier step")
        does = {
            "pass": self._pass,
            "fail": self._fail,
            "skip": self._skip,
            "start": self._start_list,
            "enter": self._enter,
            "note": self._add_note,
            "retry": self._retry,
            "next": self._next,
            "back": self._back,
        }.get(str(action))
        if does is None:
            raise Refused(f"The robot doesn't know {action!r}")
        before = self.by, self._note
        self._name(request)
        if action != "note" and isinstance(note := request.get("note"), str):
            self._note = note.strip() or self._note
        try:
            if whole_list is not None:
                self._skip_list(whole_list, request, now)
            else:
                does(request, now)
        except Refused:
            self.by, self._note = before
            raise

    def _name(self, request: dict[str, Any]) -> None:
        if isinstance(by := request.get("by"), str) and by.strip():
            self.by = by.strip()[:NAME_LENGTH]

    def _pass(self, request: dict[str, Any], now: float) -> None:
        if self.phase == "judging":
            if self._watching is not None:
                # Asked in the middle of the check: it carries on from here.
                self._answered, self._just_answered = True, True
                self.phase, self.message = "waiting", ""
            else:
                self._finish_step(True, now, self._found, operator=True)
        elif self.phase == "waiting" and self.place.step.kind == "confirm":
            self._finish_step(True, now)
        elif self.place.step.kind == "watch":
            raise Refused("The robot decides this step")
        elif self.place.step.checklist is not None:
            raise Refused("Start this list, or skip it")
        else:
            raise Refused("This step can't be passed now")

    def _fail(self, request: dict[str, Any], now: float) -> None:
        if self.phase == "failed":
            raise Refused("It has already failed")
        if self.place.step.checklist is not None:
            raise Refused("Start this list, or skip it")
        if self.phase == "judging":
            self._finish_step(False, now, self._found, operator=False)
        else:
            # Before the robot decided: what it would have found isn't known.
            self._log(self.place.path, self.place.step, "fail", now, reason="The operator said it doesn't work")
            self._rest("failed")

    @staticmethod
    def _reason(request: dict[str, Any]) -> str:
        reason = request.get("reason")
        if not isinstance(reason, str) or not reason.strip():
            raise Refused("Skipping needs a reason")
        return reason.strip()

    def _skip(self, request: dict[str, Any], now: float) -> None:
        reason = self._reason(request)
        if self.phase == "failed":
            raise Refused("It has already failed")
        self._log(self.place.path, self.place.step, "skip", now, reason=reason)
        self._go_on(now)

    def _start_list(self, request: dict[str, Any], now: float) -> None:
        if self.place.step.checklist is None:
            raise Refused("There is no list to start now")
        self._at += 1
        self._start_step(now)

    def _skipped_list(self, request: dict[str, Any]) -> int | None:
        """How deep the list is that a skip is for, if it's for a whole list the run is in."""
        for depth, parent in enumerate(self.place.parents):
            path = self.place.path[: depth + 1]
            if [request.get("path"), request.get("step")] == [list(path), parent.id]:
                if request.get("try") != self._count(path, parent.id) + 1:
                    raise Refused("That was for an earlier step")
                return depth
        return None

    def _skip_list(self, depth: int, request: dict[str, Any], now: float) -> None:
        reason = self._reason(request)
        here = self.place
        self._log(here.path[: depth + 1], here.parents[depth], "skip", now, reason=reason)
        # From the list around it: its own result is the skip.
        self._pass_by(Place(here.path[: depth + 1], here.parents[depth], here.parents[:depth]), now)

    def _pass_by(self, here: Place, now: float) -> None:
        """To the step after `here`, past every step in it if it's a list."""
        inside = (*here.parents, here.step)
        to = self._at + 1
        while to < len(self._row) and self._row[to].parents[: len(inside)] == inside:
            to += 1
        self._leave(here, to, now)

    def _enter(self, request: dict[str, Any], now: float) -> None:
        shown, value = self.place.step.shown, request.get("value")
        if self.place.step.kind != "enter" or self.phase != "waiting":
            raise Refused("There is nothing to enter now")
        if shown["value"] == "number":
            low, high, unit = shown.get("min"), shown.get("max"), shown.get("unit", "")
            if isinstance(value, bool) or not isinstance(value, int | float) or value != value:
                raise Refused("It has to be a number")
            if low is not None and value < low:
                raise Refused(f"It has to be at least {low:g} {unit}".rstrip())
            if high is not None and value > high:
                raise Refused(f"It has to be at most {high:g} {unit}".rstrip())
        elif not isinstance(value, str) or not value.strip():
            raise Refused("It can't be empty")
        elif shown["value"] == "choice" and value not in shown["choices"]:
            raise Refused(f"{value!r} isn't one of the choices")
        self._finish_step(True, now, value=value)

    def _add_note(self, request: dict[str, Any], now: float) -> None:
        if self.place.step.checklist is not None:
            raise Refused("Start this list first: notes go with its steps")
        note = request.get("note")
        if not isinstance(note, str) or not note.strip():
            raise Refused("The note is empty")
        if self.phase == "failed":
            self.results[-1]["note"] = note.strip()
        else:
            self._note = note.strip()

    def _retry(self, request: dict[str, Any], now: float) -> None:
        if self.phase == "judging" and not self.waits_for_next:
            raise Refused("Answer the question first")
        self._start_step(now)

    def _next(self, request: dict[str, Any], now: float) -> None:
        # Also after going back to a step that was done: its result stays.
        if self.phase != "failed" and self._last(self.place.path, self.place.step.id) is None:
            raise Refused("This step isn't done")
        self._go_on(now)

    def _back(self, request: dict[str, Any], now: float) -> None:
        if self._at == 0:
            raise Refused("This is the first step")
        self._at -= 1
        self._start_step(now)

    def stop(self, reason: str, now: float) -> None:
        """End the run here. The step it's at is logged as stopped.

        Args:
            reason: Why, for the log.
            now: The time, seconds.
        """
        if self.phase == "finished":
            return
        if self.phase != "failed":
            self._log(self.place.path, self.place.step, "stopped", now, reason=reason)
        self._overall = "stopped"
        self._rest("finished", reason)
