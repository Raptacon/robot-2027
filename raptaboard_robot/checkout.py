"""
Puts checklists on the dashboard, and does the robot's part of the one that's running.

Make one :class:`Checkout` in ``robot.py``, add the lists people can start,
and call :meth:`Checkout.periodic` every loop. Everything is under
``/Raptaboard/`` on NetworkTables (raptaboard's
``docs/checklists.md`` describes it, for writing another dashboard).

raptaboard keeps the lists and the run, so a checklist goes on while the robot is
off. The robot does what only it can: it looks at the sensors of the step that's open, and
runs its motors. Only a list's ``run`` steps move anything, and only while the
robot is enabled in Utility mode, away from the field, with a person holding the
step's controller button. Those need the command scheduler to be running, as in a ``TimedCommandRobot``.

Example:
    .. code-block:: python

        # in robot.py's __init__
        self.checkout = Checkout()
        self.checkout.add(after_match)

        # in robot_periodic
        self.checkout.periodic()
"""

import json
import logging
import time
from collections.abc import Callable
from typing import TYPE_CHECKING, Any

import ntcore

from raptaboard_robot.checklists import READINGS, Checklist, ChecklistError, Step
from raptaboard_robot.code_version import code_version
from raptaboard_robot.open_step import OpenStep
from raptaboard_robot.pages import FORMAT

if TYPE_CHECKING:
    from raptaboard_robot.motors import Motors

NO_SUCH_STEP = "The robot's code doesn't have this step any more. Skip it, or end the checklist and start it again"


class Checkout:
    """The robot's checklists, and the step that's open.

    Args:
        instance: The NetworkTables to use. Left out, the robot's.
        clock: Gives the time, seconds.
        code: Which code the robot has, for the reports. Left out, the git branch and commit it was deployed
            from (:mod:`raptaboard_robot.code_version`). Empty for none. Your own text has to be the same each
            time the same code starts: a checklist that's going on ends when it changes.

    Attributes:
        run: The run as raptaboard last sent it, with every result so far, or empty. An earlier answer is in
            its ``results``.
    """

    def __init__(
        self,
        *,
        instance: ntcore.NetworkTableInstance | None = None,
        clock: Callable[[], float] = time.monotonic,
        code: str | None = None,
    ) -> None:
        if code is None:
            found = code_version()
            code = found.text if found else ""
        self._code = {"code": code} if code else {}
        self._nt = instance or ntcore.NetworkTableInstance.get_default()
        self._clock = clock
        self._lists: dict[str, Checklist] = {}
        self._published: dict[str, ntcore.StringPublisher] = {}
        self._sent: dict[str, str] = {}
        self._readings: dict[str, ntcore.BooleanPublisher | ntcore.DoublePublisher] = {}
        self._motors: Motors | None = None
        self.run: dict[str, Any] = {}
        self._run_text = ""
        self._opened: tuple[Any, Any] | None = None
        self._open: OpenStep | None = None
        self._format = self._nt.get_integer_topic("/Raptaboard/Format").publish()
        self._format.set(FORMAT)
        self._run = self._nt.get_string_topic("/Raptaboard/Checklists/Run").subscribe_ex("json", "")
        self._offer = self._nt.get_string_topic("/Raptaboard/Checklists/Offer").publish()
        self._offer.set("")

    def add(self, checklist: Checklist) -> None:
        """Let people start this list. The lists in it can be started alone too.

        Add its steps first: later ones aren't sent. Pages that go with its steps are published too.

        Args:
            checklist: The list.

        Raises:
            ChecklistError: If it has a mistake, or another list has the same id.
        """
        checklist.check()
        new = {each.id: each for each in checklist.all_lists()}
        for id, each in new.items():
            if self._lists.get(id, each) is not each:
                raise ChecklistError(f"There is already another checklist with the id {id!r}.")
        for each in new.values():
            for step in each.steps:
                if step.moves is not None:
                    self._get_motors().add(each.title, step)
        for page in dict.fromkeys(checklist.pages()):
            if not page.published:
                page.publish(self._nt)
        self._lists |= new
        for id, each in new.items():
            self._publish(f"Lists/{id}", each.to_dict() | self._code)

    def _get_motors(self) -> "Motors":
        if self._motors is None:
            # Here, not at the top: a team without commands2 can still have the other steps.
            from raptaboard_robot.motors import Motors

            self._motors = Motors()
        return self._motors

    def offer(self, checklist: Checklist) -> None:
        """Suggest starting a list, after a match for example. The dashboard shows a notice; nobody has to.

        Does nothing while a run is going on: a list with a step to disable the
        robot shouldn't have itself suggested again.

        Args:
            checklist: A list that was added.

        Raises:
            ChecklistError: If it wasn't added.
        """
        if self._lists.get(checklist.id) is not checklist:
            raise ChecklistError(f"Add the checklist {checklist.title!r} before offering it.")
        if not self._going():
            self._offer.set(checklist.id)

    def periodic(self) -> None:
        """Do the open step's part. Call this every loop."""
        now = self._clock()
        self._read_run()
        doing = self._open
        if doing is not None:
            hands = self._get_motors().look(doing.step) if doing.step.moves is not None else None
            doing.update(now, answered=self.run.get("answered") is True, hands=hands)
            self._show_reading(doing.step)
        if self._motors is not None:
            # Until the step is closed, also while the operator answers: normal buttons stay off its subsystems.
            self._motors.follow(doing.step if doing is not None else None, doing is not None and doing.moving)
        self._show_step()

    def _going(self) -> bool:
        return bool(self.run) and "result" not in self.run

    def _read_run(self) -> None:
        """Take in what raptaboard says about the run, and open or close a step."""
        # Once raptaboard has gone, so has its topic: nothing is open then.
        text = self._run.get() if self._run.get_topic().exists() else ""
        if text != self._run_text:
            self._run_text = text
            try:
                run = json.loads(text) if text else {}
            except ValueError:
                run = None
            if not isinstance(run, dict):
                logging.warning("Checkout: a run that isn't one: %.200s", text)
                run = {}
            self.run = run
            if self._going():
                self._offer.set("")
        if self.run.get("open") is not True:
            self._opened = self._open = None
            return
        opened = (self.run.get("id"), self.run.get("turn"))
        if opened != self._opened:
            self._opened = opened
            step = self._find(self.run.get("path"), self.run.get("step"))
            self._open = None if step is None else OpenStep(step, self._clock())

    def _find(self, path: object, id: object) -> Step | None:
        """The step `id` of the innermost list of `path`, if it has something for the robot to do."""
        checklist = self._lists.get(str(path[-1])) if isinstance(path, list) and path else None
        steps = checklist.steps if checklist is not None else []
        return next((step for step in steps if step.id == id and step.kind in ("watch", "run")), None)

    # What's published

    def _show_step(self) -> None:
        if self._opened is None:
            self._publish("Step", {})
            return
        about = {"run": self._opened[0], "turn": self._opened[1]}
        says = {"phase": "blocked", "message": NO_SUCH_STEP} if self._open is None else self._open.says()
        self._publish("Step", about | says)

    def _show_reading(self, step: Step) -> None:
        """What the step's check reads now, for the widget on the step."""
        reading = step.reading
        if reading is None:
            return
        name = f"{READINGS}/{self.run['path'][-1]}/{step.id}"
        try:
            value = bool(reading.read()) if reading.on else float(reading.read())
        except Exception:
            return  # The check fails its step with the reason.
        if name not in self._readings:
            topic = self._nt.get_boolean_topic(name) if reading.on else self._nt.get_double_topic(name)
            self._readings[name] = topic.publish()
        self._readings[name].set(value)

    def _publish(self, name: str, value: dict[str, Any]) -> None:
        text = json.dumps(value, ensure_ascii=False)
        if self._sent.get(name) == text:
            return
        if name not in self._published:
            topic = self._nt.get_string_topic(f"/Raptaboard/Checklists/{name}")
            self._published[name] = topic.publish_ex("json", {}, ntcore.PubSubOptions(send_all=True))
        self._published[name].set(text)
        self._sent[name] = text
