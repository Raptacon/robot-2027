"""
Menus, checkboxes and labels at the top of raptaboard's window (from version 0.8.0).

They're for the few things people want whatever tab is open: the auto to run,
or which code the robot has. :func:`menu_add` shows one and
:func:`menu_remove` takes it away, so robot code can have one there only when
it's useful, such as a menu of tests only in Utility mode.

**Picking or ticking one must never move the robot.** They're small and easy to
hit by accident. For anything that starts something, use a
:class:`~raptaboard_robot.pages.Page`.

They go in a row of the robot's own, under raptaboard's two. Each is a short
name and a topic that's already on the dashboard:

======================  ============================================================
:func:`chooser`         A menu, to pick one of a chooser's names.
:func:`checkbox`        A boolean, to turn on or off.
:func:`info`            Any value, to read.
======================  ============================================================

Example:
    >>> from raptaboard_robot import checkbox, chooser, info, menu_add, menu_remove
    >>> menu_add("Auto", chooser("/Tunables/Auto mode"), hint="What autonomous runs")
    >>> menu_add("Log extra", checkbox("/Tunables/Log extra"))
    >>> menu_add("Code", info("/Telemetry/Code/version"), row=1)
    >>> menu_remove("Code")
"""

import json
import re
from dataclasses import dataclass

import ntcore

from raptaboard_robot.catalog import PageError
from raptaboard_robot.pages import FORMAT
from raptaboard_robot.widgets import check_topic

MOST = {1: 2, 2: 2, 3: 6}
"""How many the robot can have in each row at once. More would push the tabs down."""

LONGEST_TITLE = 24
"""The longest title, in characters."""

LONGEST_HINT = 200
"""The longest hint, in characters."""


@dataclass(frozen=True)
class MenuItem:
    """What an item shows. Make one with :func:`chooser`, :func:`checkbox` or :func:`info`.

    Attributes:
        kind: The kind, as raptaboard knows it.
        topic: The topic it shows.
    """

    kind: str
    topic: str


@dataclass
class _Shown:
    """An item on the dashboard now."""

    row: int
    text: str
    topic: ntcore.StringPublisher
    format: ntcore.IntegerPublisher


_shown: dict[str, _Shown] = {}
"""Every item there now, by id. A topic goes away with its publisher, so they're kept here."""

_order: dict[str, int] = {}
"""Each item's place, by id: the order they were first added in. One that comes back gets its old place."""


def chooser(topic: str) -> MenuItem:
    """A menu of a chooser's names, to pick one. It's orange until the robot has the pick.

    Args:
        topic: The chooser's topic, such as ``/Tunables/Auto mode`` for a
            ``Selectable`` published as ``Auto mode``.
    """
    return MenuItem("choices", check_topic(topic).rstrip("/"))


def checkbox(topic: str) -> MenuItem:
    """A checkbox for a boolean the dashboard may change, such as one from ``tunables.add_boolean``.

    Args:
        topic: The boolean's topic, such as ``/Tunables/Log extra``.
    """
    return MenuItem("checkbox", check_topic(topic))


def info(topic: str) -> MenuItem:
    """A value to read: text, a number or a boolean.

    Args:
        topic: The value's topic, such as ``/Telemetry/Code/version``.
    """
    return MenuItem("info", check_topic(topic))


def _id(title: str) -> str:
    id = re.sub(r"[^a-z0-9]+", "-", title.lower()).strip("-")
    if not id or len(title) > LONGEST_TITLE:
        raise PageError(f"Menu title {title!r} must have a letter or number and at most {LONGEST_TITLE} characters.")
    return id


def menu_add(
    title: str,
    item: MenuItem,
    *,
    hint: str = "",
    row: int = 3,
    warn: bool = False,
    instance: ntcore.NetworkTableInstance | None = None,
) -> None:
    """Show an item at the top of raptaboard's window, or change the one with this title.

    Adding the same one again does nothing, so it can be called every loop.

    Args:
        title: Its short name, such as ``"Auto"``.
        item: What it shows: :func:`chooser`, :func:`checkbox` or :func:`info`.
        hint: More about it, shown when the mouse is on it.
        row: 3, the robot's own row, or one of raptaboard's: 1, before the
            connection, or 2, after the lock and the bell.
        warn: Draw it in orange, as something to look at.
        instance: The NetworkTables to use. Left out, the robot's.

    Raises:
        PageError: If the title or hint is too long, there's no such row, or the row is full.

    Example:
        >>> menu_add("Pit mode", checkbox("/Tunables/Pit mode"), hint="Slower driving")
        >>> menu_remove("Pit mode")
    """
    id = _id(title)
    if not isinstance(item, MenuItem):
        raise PageError(f"{title}: the item must come from chooser(), checkbox() or info().")
    if len(hint) > LONGEST_HINT:
        raise PageError(f"{title}: the hint can have at most {LONGEST_HINT} characters.")
    if row not in MOST:
        raise PageError(f"{title}: there is no row {row}, only 1, 2 and 3.")
    others = sum(1 for other, shown in _shown.items() if other != id and shown.row == row)
    if others >= MOST[row]:
        raise PageError(f"{title}: row {row} is full, with {MOST[row]}. Remove one, or put it on a page.")

    order = _order.setdefault(id, len(_order))
    details = {"id": id, "title": title, "kind": item.kind, "topic": item.topic, "row": row, "order": order}
    if hint:
        details["hint"] = hint
    if warn:
        details["warn"] = True
    text = json.dumps(details, ensure_ascii=False)

    shown = _shown.get(id)
    if shown is None:
        nt = instance or ntcore.NetworkTableInstance.get_default()
        version = nt.get_integer_topic("/Checkout/Format").publish()
        version.set(FORMAT)
        topic = nt.get_string_topic(f"/Checkout/Bar/{id}").publish_ex("json", {})
        shown = _shown[id] = _Shown(row, "", topic, version)
    if shown.text != text:
        shown.topic.set(text)
        shown.row, shown.text = row, text


def menu_remove(title: str) -> None:
    """Take an item away. Does nothing if it isn't there.

    Args:
        title: The title it was added with.
    """
    shown = _shown.pop(_id(title), None)
    if shown is not None:
        shown.topic.close()
        shown.format.close()
