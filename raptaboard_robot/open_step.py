"""
The robot's part of a checklist: the check or the motors of the one step that's open.

You don't need this file to write a checklist; ``checklists.py`` is for that.
raptaboard keeps the run: which step is next, every result, skips and
retries. That way a checklist goes on while the robot is off, such as to read
the battery's voltage. For the step that's open, :class:`OpenStep` runs its
check or its motors, and says how it went.

It knows nothing about WPILib or NetworkTables. Time comes in as an argument,
so tests can make a minute pass at once.
"""

import logging
from dataclasses import dataclass
from typing import Any

from raptaboard_robot.checklists import Step
from raptaboard_robot.checks import Ask, Found, Look, Watching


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


class OpenStep:
    """A ``watch`` or ``run`` step, from when raptaboard opens it until it's decided.

    Args:
        step: The step.
        now: The time, seconds.

    Attributes:
        phase: ``waiting``, ``asking`` (for the operator's answer, to go on with the check) or ``done``. A ``run``
            step has ``blocked``, ``ready`` and ``running`` instead of ``waiting``.
        message: What the operator should do now.
        found: How it went, once it's ``done``.
    """

    def __init__(self, step: Step, now: float) -> None:
        self.step = step
        self.phase = "waiting"
        self.message = ""
        self.found: Found | None = None
        self._waited, self._looked = 0.0, now
        self._answered = False
        self._watching: Watching | None = None
        # A button that's already down doesn't start a motor: it has to be let go first.
        self._armed = self._on = self._was_pressed = False
        self._why_stopped = ""
        self._ran_from = now
        self._check_says = ""
        self._seen: Found | None = None
        if step.moves is not None:
            self.phase = "blocked"
        elif step.check is not None:
            self._watching = step.check(Look(now))
            self._ask_check(None)

    @property
    def moving(self) -> bool:
        """Whether the step's motors may run now."""
        return self.phase == "running"

    def says(self) -> dict[str, Any]:
        """How it's going, as raptaboard gets it (its ``schemas/checkout/step.schema.json``)."""
        shown: dict[str, Any] = {"phase": self.phase}
        if self.message:
            shown["message"] = self.message
        if self.found is not None:
            shown["passed"] = self.found.passed
            if self.found.measured:
                shown["measured"] = self.found.measured
            if self.found.reason and not self.found.passed:
                shown["reason"] = self.found.reason
            if reads := self._reads():
                shown["reads"] = reads
        return shown

    def _reads(self) -> str:
        """What the check's sensor reads now, as it may go on after the check has passed."""
        try:
            return "" if self.step.reading is None else self.step.reading.amount()
        except Exception:
            return ""  # It worked when the check looked.

    def update(self, now: float, *, answered: bool = False, hands: Hands | None = None) -> None:
        """Look at the step's check. Call this every loop.

        Args:
            now: The time, seconds.
            answered: Whether the operator said yes to what the check asked.
            hands: For a ``run`` step, its button and whether its motors can run. Without it they can't.
        """
        if self.found is not None:
            return
        if self.step.moves is not None:
            self._looked = now
            self._run_motors(now, hands or Hands(blocked="The robot can't run motors now"))
            return
        if self._watching is None:
            return
        if answered and self.phase == "asking":
            # It carries on from here.
            self._answered, self.phase, self.message = True, "waiting", ""
        # Waiting for an answer doesn't use up the step's time.
        if self.phase == "waiting":
            self._waited += now - self._looked
        self._looked = now
        limit = self.step.shown.get("limit_s")
        last = limit is not None and self._waited >= limit and self.phase == "waiting"
        self._ask_check(Look(now, self._answered, last))
        if last and self.found is None and self.phase == "waiting":
            self._decide(Found(False, reason=f"Took longer than {limit:g} s"))

    # Motors

    def _run_motors(self, now: float, hands: Hands) -> None:
        """One loop of a ``run`` step that isn't decided yet."""
        moves = self.step.moves
        assert moves is not None
        button, press = moves.button.name, "Press" if moves.toggle else "Hold"
        if hands.blocked or hands.stopped:
            if self.moving and self._seen is not None:
                self._decide(self._seen)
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
            if self.step.check is None:
                self._seen = Found(True, f"ran for {now - self._ran_from:.1f} s")
            if self._seen is not None:
                self._decide(self._seen)
                return
            self._watching = None
            self.phase, self._why_stopped = "ready", "Stopped before it was done. "
        elif self.phase == "running":
            self._check_while_running(now)
        if self.found is not None:
            return
        if self.phase == "running":
            self.message = self._while_running(button, moves.toggle) + also
        else:
            self.phase, self.message = "ready", f"{self._why_stopped}{press} {button} to start{also}"

    def _while_running(self, button: str, toggle: bool) -> str:
        """What to tell the operator while the motors run."""
        if self._seen is None and self.step.check is not None:
            keep = f"Press {button} to stop" if toggle else f"Keep holding {button}"
            return f"{keep}. {self._check_says}".rstrip(". ")
        # Their turn: the question now, so they know what to look at, and the answer once it has stopped.
        found = f"The robot saw {self._seen.measured}. " if self._seen is not None and self._seen.measured else ""
        keep = "Leave it running" if toggle else f"Keep holding {button}"
        answer = f"Press {button} to stop it and answer" if toggle else "Let go to answer"
        return f"{found}{keep} and look:\n{self.step.shown['ask']}\n{answer}"

    def _start_check(self, now: float) -> None:
        self._check_says, self._seen = "", None
        if self.step.check is not None:
            self._watching = self.step.check(Look(now))
            self._look_while_running(None)

    def _check_while_running(self, now: float) -> None:
        last = now - self._ran_from >= self.step.shown["limit_s"]
        if self._watching is not None:
            # The question is answered once the motors have stopped, so a check that asks is told yes.
            self._look_while_running(Look(now, True, last))
        if last and self.found is None:
            limit = f"{self.step.shown['limit_s']:g} s"
            if self.step.check is None or self._seen is not None:
                self._decide(self._seen or Found(True, f"ran for {limit}"))
            else:
                self._decide(Found(False, reason=f"Took longer than {limit}"))

    def _look_while_running(self, look: Look | None) -> None:
        self._ask_check(look)
        if self.found is None and self._watching is not None:
            self._check_says, self.phase = self.message, "running"

    # The check

    def _ask_check(self, look: Look | None) -> None:
        """One loop of the check: from its start when there's no look yet."""
        watching = self._watching
        assert watching is not None
        try:
            said = next(watching) if look is None else watching.send(look)
        except StopIteration as done:
            self._watching = None
            self._found(done.value)
            return
        except Exception as error:
            # A mistake in a check must not stop the robot's code.
            logging.exception("The check of step %r failed to run", self.step.id)
            self._found(Found(False, reason=f"The check has a mistake: {error}"))
            return
        if not isinstance(said, Ask):
            self.phase, self.message = "waiting", said
        elif self.step.verdict == "robot":
            self._answered = True  # There's no question on the step.
        elif not self._answered:
            self.phase, self.message = "asking", said.message

    def _found(self, found: Found) -> None:
        """The check is finished. With motors running, the operator may have yet to look."""
        verdict = self.step.verdict
        if self.moving and (verdict == "operator" or (verdict == "both" and found.passed)):
            # The robot is content: the motors run on until the operator lets go.
            self._watching, self._seen = None, found
            return
        self._decide(found)

    def _decide(self, found: Found) -> None:
        self._watching, self.found = None, found
        self.phase, self.message = "done", ""
