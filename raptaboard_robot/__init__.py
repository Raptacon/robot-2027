"""
Build raptaboard pages (dashboard tabs and Stream Deck keys) and checkout checklists from robot code.

A page is ordinary Python, so a loop can make one row per swerve module, and
a mistake (a misspelled setting, two widgets on top of each other) fails in
``python -m robotpy test`` instead of at an event.

``page.publish()`` in ``robot.py`` makes the page a tab in raptaboard, shown by its
"Robot pages" checkbox (from version 0.8.0). ``page.save(...)`` writes a layout file instead, which
raptaboard opens like any other, with no robot.

This folder uses nothing else in this project, so other teams can copy it.

Example:
    >>> from raptaboard_robot import Page, choices, gauge, graph, line, slider, step
    >>> page = Page("flywheel", "Flywheel")
    >>> rpm, setpoint = "/Telemetry/Flywheel/rpm", "/Tunables/Flywheel/setpoint"
    >>> page.row(graph(rpm, line(setpoint, "Wanted"), title="Speed", size=(6, 3)))
    >>> page.row(slider(setpoint, 0, 6000, title="Setpoint"), gauge(rpm, 0, 6000))
    >>> page.deck(choices(setpoint, {"Off": 0, "2000": 2000}), step(setpoint, 100), step(setpoint, -100))
    >>> page.save("flywheel.json")  # doctest: +SKIP

Then in raptaboard use Open (Ctrl+O) and pick ``flywheel.json``. On the robot,
``page.publish()`` instead.

A checklist takes the pit crew through checking the robot, one step at a time.
Some steps ask a person, and some the robot decides by watching its sensors:

    >>> from raptaboard_robot import Checklist, beam_break
    >>> after_match = Checklist("after-match", "After match", when="match")
    >>> after_match.confirm("look", "Nothing loose or bent")
    >>> after_match.watch("beam", "Block the feeder's beam", beam_break(lambda: False), ask="Does it show broken?")

A step can also run motors while someone holds a controller button, and nothing else can
use that subsystem meanwhile (:meth:`Checklist.run`). A page can have such buttons
too, there while it's the one open in raptaboard (:meth:`Page.control`), or only say what
the buttons and sticks you've bound yourself do (:meth:`Page.hint`).

A menu, checkbox or label can also go at the top of raptaboard's window, there
whatever tab is open (``raptaboard_robot/menus.py``):

    >>> from raptaboard_robot import chooser, menu_add, menu_remove
    >>> menu_add("Auto", chooser("/Tunables/Auto mode"))
    >>> menu_remove("Auto")

``raptaboard_robot/checkout.py`` puts them on the dashboard (raptaboard 0.8.0
shows them), ``raptaboard_robot/checks.py`` has every check.
"""

from raptaboard_robot.catalog import PageError
from raptaboard_robot.checklists import Checklist, ChecklistError
from raptaboard_robot.checks import beam_break, moved, pressed, seen, within
from raptaboard_robot.controls import controller_button
from raptaboard_robot.deck import choices, hold_key, set_key, step, toggle_key
from raptaboard_robot.menus import MenuItem, checkbox, chooser, info, menu_add, menu_remove
from raptaboard_robot.pages import Layout, Page
from raptaboard_robot.widgets import (
    Widget,
    camera,
    command,
    field,
    gauge,
    graph,
    heading,
    label,
    light,
    line,
    number,
    pid,
    slider,
    switch,
    table,
    text,
    toggle_button,
    widget,
)

__all__ = [
    "Checklist",
    "ChecklistError",
    "Layout",
    "MenuItem",
    "Page",
    "PageError",
    "Widget",
    "beam_break",
    "camera",
    "checkbox",
    "choices",
    "chooser",
    "command",
    "controller_button",
    "field",
    "gauge",
    "graph",
    "heading",
    "hold_key",
    "info",
    "label",
    "light",
    "line",
    "menu_add",
    "menu_remove",
    "moved",
    "number",
    "pid",
    "pressed",
    "seen",
    "set_key",
    "slider",
    "step",
    "switch",
    "table",
    "text",
    "toggle_button",
    "toggle_key",
    "widget",
    "within",
]
