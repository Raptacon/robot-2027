"""
Build raptaboard pages (dashboard tabs and Stream Deck keys) from robot code.

A page is ordinary Python, so a loop can make one row per swerve module, and
a mistake (a misspelled setting, two widgets on top of each other) fails in
``python -m robotpy test`` instead of at an event.

Today a page is saved as a layout file, which raptaboard opens like any
other. Showing a page straight from a running robot comes later (raptaboard's
``docs/checklists.md`` has the plan).

This folder uses nothing else in this project, so other teams can copy it.

Example:
    >>> from raptaboard_robot import Page, choices, gauge, graph, line, slider, step
    >>> page = Page("flywheel", "Flywheel")
    >>> rpm, setpoint = "/Telemetry/Flywheel/rpm", "/Tunables/Flywheel/setpoint"
    >>> page.row(graph(rpm, line(setpoint, "Wanted"), title="Speed", size=(6, 3)))
    >>> page.row(slider(setpoint, 0, 6000, title="Setpoint"), gauge(rpm, 0, 6000))
    >>> page.deck(choices(setpoint, {"Off": 0, "2000": 2000}), step(setpoint, 100), step(setpoint, -100))
    >>> page.save("flywheel.json")  # doctest: +SKIP

Then in raptaboard use Open (Ctrl+O) and pick ``flywheel.json``.
"""

from raptaboard_robot.catalog import PageError
from raptaboard_robot.deck import choices, hold_key, set_key, step, toggle_key
from raptaboard_robot.pages import Layout, Page
from raptaboard_robot.widgets import (
    Widget,
    camera,
    command,
    field,
    gauge,
    graph,
    label,
    light,
    line,
    number,
    pid,
    slider,
    switch,
    text,
    toggle_button,
    widget,
)

__all__ = [
    "Layout",
    "Page",
    "PageError",
    "Widget",
    "camera",
    "choices",
    "command",
    "field",
    "gauge",
    "graph",
    "hold_key",
    "label",
    "light",
    "line",
    "number",
    "pid",
    "set_key",
    "slider",
    "step",
    "switch",
    "text",
    "toggle_button",
    "toggle_key",
    "widget",
]
