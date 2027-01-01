"""
Pages: a dashboard tab, and its Stream Deck keys, made by code.

:meth:`Page.row` places widgets left to right, and the next row goes below.
With :meth:`Page.publish` it's one of the tabs raptaboard's "Robot pages"
checkbox shows, and :meth:`Page.save` writes a layout file for raptaboard to open.

Example:
    >>> from raptaboard_robot.pages import Page
    >>> from raptaboard_robot.widgets import light, number
    >>> page = Page("arms", "Arms")
    >>> for side in ("left", "right"):
    ...     page.row(light(f"/Telemetry/{side}/connected"), number(f"/Telemetry/{side}/angle_rad", unit="rad"))
    >>> [(w.title, at) for w, at in page.placed]
    [('connected', (0, 0)), ('angle_rad', (1, 0)), ('connected', (0, 1)), ('angle_rad', (1, 1))]
"""

import json
import re
from collections.abc import Callable, Iterable
from pathlib import Path
from typing import TYPE_CHECKING, Any

import ntcore

from raptaboard_robot.catalog import DECKS, PageError
from raptaboard_robot.widgets import Widget

if TYPE_CHECKING:
    from commands2 import Command, Subsystem

    from raptaboard_robot.controls import ControllerButton
    from raptaboard_robot.page_controls import Controls, PageMotors

CELL = 128.0
"""One grid cell in a layout file, pixels."""

FORMAT = 2
"""The version of what's published under ``/Checkout/``, for dashboards to check."""

_published: list["Page"] = []
"""Every published page. A topic goes away with its page, so none is dropped while robot code runs."""

Placed = tuple[Widget, tuple[float, float]]
"""A widget and the (column, row) of its top left corner."""

Key = Widget | Iterable[Widget]
"""One key, or several made together, as ``choices`` does."""


def _overlaps(at: tuple[float, float], size: tuple[float, float], other: tuple[float, float], other_size) -> bool:
    # A tiny gap is allowed for, as opened files can have fractions of a cell.
    return all(at[i] + size[i] > other[i] + 1e-6 and other[i] + other_size[i] > at[i] + 1e-6 for i in (0, 1))


def _deck_size(model: str) -> tuple[int, int]:
    if model not in DECKS:
        raise PageError(f"There is no Stream Deck model {model!r}, only: {', '.join(DECKS)}.")
    return DECKS[model]


def _arrange(keys: list[Widget], columns: int, rows: int) -> list[Placed] | None:
    """Put each key in the first free place, along each row from the top left. None if they don't fit."""
    placed: list[Placed] = []

    def fits(key: Widget, at: tuple[float, float]) -> bool:
        width, height = key.key_size()
        inside = at[0] + width <= columns and at[1] + height <= rows
        return inside and not any(_overlaps(at, (width, height), other_at, w.key_size()) for w, other_at in placed)

    # Keys placed by hand first, so the others go round them.
    for key in sorted(keys, key=lambda k: k.at is None):
        places = [key.at] if key.at is not None else [(c, r) for r in range(rows) for c in range(columns)]
        at = next((place for place in places if fits(key, place)), None)
        if at is None:
            return None
        placed.append((key, at))
    return placed


def _hint_lights() -> "PageMotors | None":
    """What reads the hints' buttons every loop. Without commands2 there is none, and hints are shown unlit.

    Called when a hint is made, as publishing may happen in a subsystem's periodic, too late for a new subsystem.
    """
    try:
        from raptaboard_robot.page_controls import page_motors
    except ImportError:
        return None
    return page_motors()


class Page:
    """One tab on the dashboard, with its Stream Deck keys.

    Args:
        id: A short name for files and topics: small letters, digits and ``-``.
        title: The tab's name.

    Attributes:
        placed: Every widget so far and its (column, row).
        decks: The arranged keys for each Stream Deck model.
        controls: What a controller's buttons run while the page is open, if :meth:`control` added any.
        hints: What the robot's own buttons and sticks do, from :meth:`hint`.
        scale: How big it's drawn: a percentage such as ``75``, or ``"fit"`` to fill the window. ``None``
            for the usual size, or smaller if it doesn't fit.
    """

    def __init__(self, id: str, title: str) -> None:
        if not re.fullmatch(r"[a-z0-9][a-z0-9-]{0,63}", id):
            raise PageError(f"Page id {id!r} can only have small letters, digits and '-' (64 at most).")
        if not title.strip():
            raise PageError("A page needs a title.")
        self.id = id
        self.title = title
        self.placed: list[Placed] = []
        self.decks: dict[str, list[Placed]] = {}
        self.controls: Controls | None = None
        self.hints: list[dict[str, Any]] = []
        self._hint_lights: dict[int, Callable[[], bool]] = {}
        """Reads whether a hint's button is in use, by the hint's place in ``hints``."""
        self.scale: int | str | None = None
        self._show: ntcore.StringPublisher | None = None
        self._topic: ntcore.StringPublisher | None = None
        self._nt = ntcore.NetworkTableInstance.get_default()
        self._format: ntcore.IntegerPublisher | None = None

    def _place(self, widget: Widget, at: tuple[float, float]) -> None:
        for other, other_at in self.placed:
            if _overlaps(at, widget.page_size(), other_at, other.page_size()):
                raise PageError(
                    f"{self.title}: {widget.title!r} at {at} is on top of {other.title!r} at {other_at}. "
                    "Move one, or make it smaller."
                )
        self.placed.append((widget, at))

    def row(self, *widgets: Widget) -> None:
        """Add widgets left to right, below everything already on the page.

        A widget made with ``at`` goes to that place instead.

        Args:
            widgets: The widgets, from the left.

        Raises:
            PageError: If two widgets would overlap.
        """
        top = max((at[1] + w.page_size()[1] for w, at in self.placed), default=0)
        column = 0
        for widget in widgets:
            if widget.at is not None:
                self._place(widget, widget.at)
            else:
                self._place(widget, (column, top))
                column += widget.page_size()[0]

    def deck(self, *keys: Key, models: Iterable[str] | None = None) -> None:
        """Set the page's Stream Deck keys, the most important first.

        They are arranged for each model. On a deck that is too small, keys
        made with ``optional=True`` are left off, the last ones first.

        Args:
            keys: The keys. A list, such as ``choices`` makes, adds all of its keys.
            models: Only these models, such as ``["mk2", "xl"]``. Left out, every model.

        Raises:
            PageError: If the keys that aren't optional don't fit on a model.
        """
        every: list[Widget] = []
        for key in keys:
            every.extend([key] if isinstance(key, Widget) else key)
        if not every:
            raise PageError(f"{self.title}: deck needs at least one key.")
        arranged: dict[str, list[Placed]] = {}
        for model in DECKS if models is None else models:
            columns, rows = _deck_size(model)
            left = list(every)
            while (placed := _arrange(left, columns, rows)) is None:
                last = next((i for i in reversed(range(len(left))) if left[i].optional), None)
                if last is None:
                    raise PageError(
                        f"{self.title}: the keys don't fit on the {model} Stream Deck ({columns} by {rows} keys). "
                        "Make some optional=True, or list the models to use with models=[...]."
                    )
                del left[last]
            arranged[model] = placed
        self.decks.update(arranged)

    def deck_for(self, model: str, *keys: Key) -> None:
        """Set one Stream Deck model's keys, in place of what :meth:`deck` arranged for it.

        Use ``at=(column, row)`` on a key to choose its place.

        Args:
            model: The model, such as ``"xl"``.
            keys: The keys.
        """
        self.deck(*keys, models=[model])

    def hint(
        self,
        title: str,
        button: str,
        *,
        controller: int | str = 0,
        port: int | None = None,
        how: str = "",
        label: str = "",
    ) -> None:
        """Show what one of the robot's own buttons, sticks or triggers does, above the page.

        It's only text and a picture. The button is one your robot code has bound already, in
        its usual way, and works as it does without the page. Nothing checks that it's bound or that the
        hint is right, so change both together. For a button that this page runs, use :meth:`control`.

        The picture lights up while the button is down, or the stick or trigger is moved, so a person can
        see they have the right one. That needs the controller's number, and the robot's command
        scheduler running, as in a ``TimedCommandRobot``. It only reads the controller.

        Args:
            title: What it does, in a few words, such as ``"Run the intake"``.
            button: Its place: one of :data:`~raptaboard_robot.controls.BUTTONS`, such as ``"face_down"`` for
                A on an Xbox controller, or of :data:`~raptaboard_robot.controls.STICKS`.
            controller: Its number in the Driver Station, or what people call it, such as ``"driver"``.
            port: Its number too, when `controller` is a name. Without it the picture doesn't light up.
            how: What the person does with it. Match how your code binds it (in brackets):

                - ``"press"``: tap it once and something happens once, such as "Next test" or "Zero the
                  gyro". Letting go changes nothing (``on_true``).
                - ``"hold"``: it runs only while it's down, and stops when let go (``while_true``).
                - ``"toggle"``: tap it to start, and tap it again to stop (``toggle_on_true``).
                - ``"move"``: push a stick.

                Left out, it's ``"press"`` for a button, ``"hold"`` for a trigger and ``"move"`` for a stick.
            label: What's printed on it, such as ``"Cross"``. Left out, the Xbox name.

        Raises:
            PageError: If something here can't be shown.

        Example:
            >>> page = Page("intake", "Intake")
            >>> page.hint("Run the intake", "face_right", controller="mechanisms", port=1, how="hold")
            >>> page.hint("Drive", "left_stick_move", controller=0)
            >>> [hint["control"] for hint in page.hints]
            ['hold', 'move']
        """
        # Here, not at the top: pages alone don't need wpilib.
        from raptaboard_robot.controls import BUTTONS, STICKS, check_port, in_use

        where = f"{self.title}, hint {title!r}"
        places = BUTTONS | STICKS
        if not title.strip():
            raise PageError(f"{self.title}: a hint needs a title.")
        if button not in places:
            raise PageError(f"{where}: there is no button {button!r}. Use one of {', '.join(places)}.")
        usual = "press" if button in BUTTONS else "move" if button.endswith("_move") else "hold"
        if (how or usual) not in ("press", "hold", "toggle", "move"):
            raise PageError(f"{where}: how is press, hold, toggle or move, not {how!r}.")
        which: dict[str, Any] = {"button": button, "label": label.strip() or places[button]}
        if isinstance(controller, str):
            if not controller.strip():
                raise PageError(f"{where}: give the controller's number or its name.")
            which["name"] = controller.strip()
        elif port is not None:
            raise PageError(f"{where}: give the number once, as controller or as port.")
        else:
            port = controller
        if port is not None:
            try:
                check_port(port)
            except ValueError as error:
                raise PageError(f"{where}: {error}") from error
            which["port"] = port
            self._hint_lights[len(self.hints)] = in_use(port, button)
            _hint_lights()
        self.hints.append({"title": title.strip(), "hint": True, "control": how or usual, "controller": which})

    def control(
        self,
        title: str,
        command: "Command",
        *,
        button: "ControllerButton",
        limit_s: float,
        toggle: bool = False,
        also_own: "Iterable[Subsystem]" = (),
    ) -> None:
        """Let a controller button run motors while this page is open in raptaboard.

        This is the ready-made way to run motors from a page, for a test with no buttons of its own. To only
        say what buttons you've bound yourself do, use :meth:`hint`; a page can have both.

        The page shows each button and what it does. Its widgets can set how, such as a
        slider for the speed, while the button decides whether it runs at all.

        They run only while the robot is enabled in Utility mode with no FMS. They stop when
        the button is let go, the time is up, or raptaboard shows something else.
        **Ending the command must stop the motors.**

        While the page is open then, it owns the subsystems of all its controls: their default
        commands and normal buttons do nothing. One control runs at a time. A checklist's
        ``run`` step comes first, and the page's controls wait until it's done.

        The robot's command scheduler has to be running, as in a ``TimedCommandRobot``.
        Nothing else has to be called every loop.

        Args:
            title: What it does, in a few words, such as ``"Spin at the setpoint"``.
            command: What to run. Make it for this page only, with its subsystem as a requirement, as usual.
            button: The button, from :func:`~raptaboard_robot.controls.controller_button`.
            limit_s: The most seconds it may run at a time (600 at most).
            toggle: One press turns the motors on and the next off, for when a person can't hold
                the button. Disabling the robot or leaving the page turns it off as well.
            also_own: More subsystems to keep the robot's own commands off, such as the
                drivetrain, so the sticks don't drive.

        Raises:
            PageError: If something here can't work, or the page is published already.

        Example:
            .. code-block:: python

                a = controller_button(0, "face_down")
                page.row(slider("/Tunables/Flywheel/setpoint", 0, 6000), gauge(RPM, 0, 6000))
                page.control("Spin at the setpoint", shooter.follow_setpoint(), button=a, limit_s=60)
                page.publish()
        """
        self._get_controls().add(title, command, button, limit_s, toggle, tuple(also_own))

    def idle(self, command: "Command") -> None:
        """Run `command` while the page has its subsystems and no button is held.

        An arm needs one that holds it up, as its default command is off then.

        Args:
            command: What to run. Make it for this page only.

        Raises:
            PageError: If the page has one, is published already, or `command` is used elsewhere.
        """
        self._get_controls().set_idle(command)

    def _get_controls(self) -> "Controls":
        if self.published:
            raise PageError(f"{self.title}: add its controls before publishing it.")
        if self.controls is None:
            # Here, not at the top: a team without commands2 can still have pages with no controls.
            from raptaboard_robot.page_controls import Controls

            self.controls = Controls(self)
        return self.controls

    def tabs(self) -> list[dict[str, Any]]:
        """The page as tabs of a layout file: the page, then one for each Stream Deck model."""
        page = _tab(self.title, [(w, at, w.page_size()) for w, at in self.placed])
        if self.scale is not None:
            page["scale"] = self.scale
        decks = [
            _tab(f"Deck: {self.title} ({model})", [(w, at, w.key_size()) for w, at in keys])
            | {"deck": {"model": model}}
            for model, keys in self.decks.items()
        ]
        return [page, *decks]

    def to_dict(self) -> dict[str, Any]:
        """The page as the dashboard gets it (raptaboard's ``schemas/checkout/page.schema.json``)."""
        tab, *decks = self.tabs()
        page: dict[str, Any] = {"id": self.id, "title": self.title, "tab": tab}
        if decks:
            page["decks"] = decks
        # The hints last: the state counts the others from 0.
        controls = [] if self.controls is None else [control.to_dict() for control in self.controls.all]
        if controls or self.hints:
            page["controls"] = [*controls, *self.hints]
        return page

    @property
    def published(self) -> bool:
        """Whether the page is on the dashboard now."""
        return self._topic is not None

    def publish(self, instance: ntcore.NetworkTableInstance | None = None) -> None:
        """Make the page one of raptaboard's Robot pages (from version 0.8.0). :meth:`show` opens it too.

        Call it once, from ``robot.py``'s ``__init__``. After changing the
        page, call it again: a dashboard that has it open shows the new one.
        For a page that's only wanted at times, see :meth:`withdraw`.

        Args:
            instance: The NetworkTables to use the first time. Left out, the robot's.

        Raises:
            PageError: If the page has no widgets.

        Example:
            .. code-block:: python

                # in robot.py's __init__
                flywheel_page().publish()
        """
        if not self.placed:
            raise PageError(f"{self.title}: add a widget before publishing the page.")
        if self._topic is None:
            nt = instance or ntcore.NetworkTableInstance.get_default()
            self._format = nt.get_integer_topic("/Checkout/Format").publish()
            self._format.set(FORMAT)
            self._topic = nt.get_string_topic(f"/Checkout/Pages/{self.id}").publish_ex("json", {})
            _published.append(self)
            if self.controls is not None:
                self.controls.start(nt)
            self._nt = nt
        if self._hint_lights and (lights := _hint_lights()) is not None:
            lights.add_hints(self, self._nt)
        self._topic.set(json.dumps(self.to_dict(), ensure_ascii=False, allow_nan=False))

    def show(self, instance: ntcore.NetworkTableInstance | None = None) -> None:
        """Open the page in raptaboard, such as when its test is picked. Publishes it if it isn't yet.

        It opens at once, unless someone is in the middle of something there or has turned
        off "Robot code can switch tabs". Call it once each time, not every loop: people
        can look at another tab afterwards. :meth:`withdraw` takes them back to the tab
        they were on.

        It uses the topic Elastic's library picks tabs with, so
        ``elasticlib.select_tab("Flywheel")`` opens a page by its title too.

        Args:
            instance: The NetworkTables to use the first time. Left out, the robot's.

        Raises:
            PageError: If the page has no widgets.

        Example:
            .. code-block:: python

                # in robot.py, when Utility mode starts
                self.wheel_page.show()
        """
        if self._topic is None:
            self.publish(instance)
        if self._show is None:
            nt = instance or ntcore.NetworkTableInstance.get_default()
            # Asking for the same page twice counts twice.
            every = ntcore.PubSubOptions(send_all=True, keep_duplicates=True)
            self._show = nt.get_string_topic("/Elastic/SelectedTab").publish(every)
        # By its topic, as a tab in someone's layout can have the page's title.
        self._show.set(f"/Checkout/Pages/{self.id}")

    def hints_in_use(self) -> list[int]:
        """The hints whose button is down, or stick or trigger moved, as places in :meth:`to_dict`'s controls."""
        first = 0 if self.controls is None else len(self.controls.all)
        return [first + place for place, used in self._hint_lights.items() if used()]

    def withdraw(self) -> None:
        """Take the page off the dashboard, such as when its test ends.

        It goes at once, also for someone looking at it or with its keys on
        the Stream Deck. :meth:`publish` brings it back. Does nothing if it
        isn't published.

        Example:
            .. code-block:: python

                # in a test's command
                def initialize(self) -> None:
                    self.page.publish()

                def end(self, interrupted: bool) -> None:
                    self.page.withdraw()
        """
        if self._topic is None:
            return
        self._topic.close()
        self._topic = None
        _published.remove(self)

    def save(self, path: str | Path) -> None:
        """Write the page as a layout file. An existing file is replaced.

        Args:
            path: The file, such as ``"flywheel.json"``.
        """
        Layout(self).save(path)

    @classmethod
    def from_file(cls, path: str | Path, id: str, tab: str | None = None) -> "Page":
        """Start a page from a tab arranged by hand in raptaboard.

        Right-click the tab in raptaboard (from version 0.8.0), pick **Copy as page**, and paste it into a
        file in the robot project. A whole saved layout works too.

        Code can still add rows, hints and keys. The file's Stream Deck tabs aren't read.

        Give the path from your own code's folder, as in the example: the robot may run it from another one.

        Args:
            path: The file.
            id: The page's id.
            tab: The tab's name. It can be left out if the file has only one.

        Raises:
            PageError: If the file isn't a layout, or it isn't clear which tab to use.

        Example:
            .. code-block:: python

                page = Page.from_file(Path(__file__).parent / "pages" / "flywheel.json", "flywheel")
                page.publish()
        """
        try:
            layout = json.loads(Path(path).read_text(encoding="utf-8"))
            tabs = {t["name"]: t for t in layout["tabs"] if "deck" not in t}
            if tab is None and len(tabs) == 1:
                tab = next(iter(tabs))
            if tab not in tabs:
                raise PageError(f"{path}: choose a tab with tab=..., one of: {', '.join(tabs)}.")
            page = cls(id, tab)
            cell = layout.get("grid_size", CELL)
            page.scale = tabs[tab].get("scale")
            grid = tabs[tab]["grid_layout"]
            holders = [(w, w.get("children", [])) for w in grid.get("layouts", [])]
            for w, children in [*holders, *((w, None) for w in grid["containers"])]:
                size = (w["width"] / cell, w["height"] / cell)
                at = (w["x"] / cell, w["y"] / cell)
                made = Widget(w["type"], w["title"], w.get("properties", {}), size, children=children)
                # Not _place: raptaboard lets people put one partly over another on purpose.
                page.placed.append((made, at))
        except (KeyError, TypeError, AttributeError, json.JSONDecodeError) as error:
            raise PageError(f"{path} isn't a raptaboard layout file: {error!r}") from error
        return page


def _tab(name: str, widgets: list[tuple[Widget, tuple[float, float], tuple[float, float]]]) -> dict[str, Any]:
    def container(w: Widget, at: tuple[float, float], size: tuple[float, float]) -> dict[str, Any]:
        return {
            "title": w.title,
            "x": at[0] * CELL,
            "y": at[1] * CELL,
            "width": size[0] * CELL,
            "height": size[1] * CELL,
            "type": w.kind,
            "properties": w.settings,
        }

    layouts = [container(*each) | {"children": each[0].children} for each in widgets if each[0].children is not None]
    containers = [container(*each) for each in widgets if each[0].children is None]
    return {"name": name, "grid_layout": {"layouts": layouts, "containers": containers}}


class Layout:
    """Several pages in one layout file.

    Args:
        pages: The pages, in tab order.

    Raises:
        PageError: If two pages have the same id or title.
    """

    def __init__(self, *pages: Page) -> None:
        for what in ("id", "title"):
            names = [getattr(page, what) for page in pages]
            twice = next((name for name in names if names.count(name) > 1), None)
            if twice is not None:
                raise PageError(f"Two pages have the {what} {twice!r}.")
        self.pages = pages

    def to_dict(self) -> dict[str, Any]:
        """The layout file's contents."""
        tabs = [tab for page in self.pages for tab in page.tabs()]
        return {"version": 1.0, "grid_size": int(CELL), "tabs": tabs}

    def save(self, path: str | Path) -> None:
        """Write the layout file. An existing file is replaced.

        Args:
            path: The file, such as ``"pit.json"``.
        """
        Path(path).write_text(json.dumps(self.to_dict(), indent=2, allow_nan=False) + "\n", encoding="utf-8")
