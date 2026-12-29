"""
Puts checklists on the dashboard: publishes them, takes the operator's answers and keeps the run going.

Make one :class:`Checkout` in ``robot.py``, add the lists people can start,
and call :meth:`Checkout.periodic` every loop. raptaboard shows them from
version 0.8.0; everything is under ``/Checkout/`` (raptaboard's
``docs/checklists.md`` describes it, for writing another dashboard).

A run can only be started while the robot is disabled. Only a list's ``run``
steps move anything, and only while the robot is enabled in Utility mode, away
from the field, with a person holding the step's controller button. Those need
the command scheduler to be running, as in a ``TimedCommandRobot``.

Example:
    .. code-block:: python

        # in robot.py's __init__
        self.checkout = Checkout(Path(wpilib.get_operating_directory()) / "checkout")
        self.checkout.add(after_match)

        # in robot_periodic
        self.checkout.periodic(enabled=self.is_enabled())
"""

import json
import logging
import os
import time
from collections.abc import Callable
from pathlib import Path
from typing import TYPE_CHECKING, Any

import ntcore

from raptaboard_robot.checklists import READINGS, Checklist, ChecklistError
from raptaboard_robot.run import NAME_LENGTH, NOTES_LENGTH, Refused, Run

if TYPE_CHECKING:
    from raptaboard_robot.motors import Motors

FORMAT = 1
"""The version of what's published, for dashboards to check."""

MOST_NAMES = 20
"""How many names to remember."""


class Checkout:
    """The robot's checklists and the run that's going on.

    Args:
        folder: Where to keep the last run's number and the names used, so a
            restart doesn't forget them. None keeps them only until robot code stops.
        instance: The NetworkTables to use. Left out, the robot's.
        clock: Gives the time, seconds.

    Attributes:
        run: The run going on, or the last one, or None.
    """

    def __init__(
        self,
        folder: Path | str | None = None,
        *,
        instance: ntcore.NetworkTableInstance | None = None,
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._nt = instance or ntcore.NetworkTableInstance.get_default()
        self._clock = clock
        self._file = None if folder is None else Path(folder) / "checkout.json"
        self._lists: dict[str, Checklist] = {}
        self._published: dict[str, ntcore.StringPublisher] = {}
        self._sent: dict[str, str] = {}
        self._readings: dict[str, ntcore.BooleanPublisher | ntcore.DoublePublisher] = {}
        self._last_run = 0
        self._names: list[str] = []
        self._event = ""
        self._match = ""
        """The last ones entered, for the next run to start with."""
        self._offer = ""
        self._answered: dict[str, str] = {}
        self.run: Run | None = None
        self._motors: Motors | None = None
        self._read_file()
        self._format = self._nt.get_integer_topic("/Checkout/Format").publish()
        self._format.set(FORMAT)
        # Every request, not only the newest: two taps can arrive in one loop.
        every = ntcore.PubSubOptions(send_all=True, keep_duplicates=True, poll_storage=50)
        topic = self._nt.get_string_topic("/Checkout/Request")
        # raptaboard sends "json". A plain string is the easy way for another
        # dashboard. A subscriber's queue only fills if its type is the same.
        self._requests = [topic.subscribe_ex(type_string, "", every) for type_string in ("json", "string")]
        self._show_state()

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
            self._publish(f"Lists/{id}", each.to_dict())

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
            self._offer = checklist.id

    def periodic(self, *, enabled: bool) -> None:
        """Take the operator's answers and look at the step's check. Call this every loop.

        Args:
            enabled: Whether the robot is enabled. A run can't be started then.
        """
        now = self._clock()
        for requests in self._requests:
            for sent in requests.read_queue():
                self._take(sent.value, enabled, now)
        if self._going():
            step = self.run.place.step
            self.run.update(now, self._get_motors().look(step) if step.moves is not None else None)
        if self._motors is not None:
            # Also after an answer: the run may be at another step by now, and the motors have to stop.
            self._motors.follow(
                self.run.place.step if self._going() else None, self.run is not None and self.run.moving
            )
        self._show_state()
        self._show_reading()

    def _going(self) -> bool:
        return self.run is not None and self.run.phase != "finished"

    def _take(self, text: str, enabled: bool, now: float) -> None:
        try:
            request = json.loads(text)
        except ValueError:
            request = None
        if not isinstance(request, dict) or not isinstance(request.get("id"), str):
            logging.warning("Checkout: a request that isn't one: %.200s", text)
            return
        if request["id"] == self._answered.get("id"):
            return  # The same tap, sent twice.
        self._answered = {"id": request["id"]}
        try:
            if request.get("action") == "begin":
                self._begin(request, enabled, now)
            elif self.run is None:
                raise Refused("No checklist is running")
            else:
                self.run.answer(request, now=now)
        except Refused as why:
            self._answered["refused"] = str(why)

    def _begin(self, request: dict[str, Any], enabled: bool, now: float) -> None:
        checklist = self._lists.get(str(request.get("list")))
        if checklist is None:
            raise Refused("The robot doesn't have that checklist")
        # The dashboard keeps its last request and sends it again when robot
        # code restarts: the number stops that from starting a run by itself.
        if request.get("run") != self._last_run + 1:
            raise Refused("That run is over")
        if self._going():
            raise Refused("Finish or end the checklist that's running first")
        if enabled:
            raise Refused("Disable the robot first")

        def words(name: str, most: int = NAME_LENGTH) -> str:
            given = request.get(name)
            return given.strip()[:most] if isinstance(given, str) else ""

        self._event, self._match = words("event"), words("match")
        self.run = Run(
            checklist,
            number=self._last_run + 1,
            by=words("by"),
            event=self._event,
            match=self._match,
            notes=words("notes", NOTES_LENGTH),
            now=now,
        )
        self._last_run += 1
        self._offer = ""
        self._remember_name()
        self._write_file()

    def _remember_name(self) -> bool:
        """Put the run's name first. Returns whether that changed anything."""
        by = self.run.by if self.run is not None else ""
        if not by or self._names[:1] == [by]:
            return False
        self._names = [by, *(name for name in self._names if name != by)][:MOST_NAMES]
        return True

    # What's published

    def _show_state(self) -> None:
        if self.run is None:
            # With no run yet, those of the last one before robot code restarted.
            about = {"event": self._event, "match": self._match}
            state: dict[str, Any] = {name: text for name, text in about.items() if text}
        else:
            state = self.run.state()
        if self._going():
            if self._remember_name():
                self._write_file()
        else:
            state["next_run"] = self._last_run + 1
            if self._offer:
                state["offer"] = {"list": self._offer}
            if self.run is not None:
                self._publish("LastRun", self.run.state())
        if self._names:
            state["names"] = self._names
        if self._answered:
            state["answered"] = self._answered
        self._publish("State", state)

    def _show_reading(self) -> None:
        """What the step's check reads now, for the widget on the step."""
        if not self._going():
            return
        place = self.run.place
        reading = place.step.reading
        if reading is None:
            return
        name = f"{READINGS}/{place.path[-1]}/{place.step.id}"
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
            topic = self._nt.get_string_topic(f"/Checkout/{name}")
            self._published[name] = topic.publish_ex("json", {}, ntcore.PubSubOptions(send_all=True))
        self._published[name].set(text)
        self._sent[name] = text

    # What's kept

    def _read_file(self) -> None:
        if self._file is None or not self._file.exists():
            return
        try:
            kept = json.loads(self._file.read_text(encoding="utf-8"))
            self._last_run = int(kept["last_run"])
            self._names = [str(name) for name in kept.get("names", [])][:MOST_NAMES]
            self._event, self._match = str(kept.get("event", "")), str(kept.get("match", ""))
        except (OSError, ValueError, KeyError, TypeError) as error:
            logging.warning("Checkout: starting over, as %s can't be read: %s", self._file, error)

    def _write_file(self) -> None:
        if self._file is None:
            return
        try:
            self._file.parent.mkdir(parents=True, exist_ok=True)
            # Written beside it and swapped in, so losing power leaves the old one whole.
            new = self._file.with_suffix(".new")
            keep = {"last_run": self._last_run, "names": self._names, "event": self._event, "match": self._match}
            new.write_text(json.dumps(keep), encoding="utf-8")
            os.replace(new, self._file)
        except OSError as error:
            logging.warning("Checkout: can't save %s: %s", self._file, error)
