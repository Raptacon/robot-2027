"""
What raptaboard can show: its widgets, their settings and the Stream Decks.

The list is ``catalog.json``, written by raptaboard itself, so this code and
raptaboard agree on every name. To update it for a newer raptaboard::

    raptaboard-cli widgets --json > raptaboard_robot/catalog.json

You don't need this file to make a page. The page builder uses it to check
your widgets and to suggest the right name after a typo.

Example:
    >>> from raptaboard_robot.catalog import check_settings
    >>> check_settings("Radial Gauge", ["min_value", "max_valeu"])
    Traceback (most recent call last):
    ...
    raptaboard_robot.catalog.PageError: Radial Gauge has no setting 'max_valeu'. Did you mean 'max_value'?
"""

import difflib
import json
from collections.abc import Iterable
from pathlib import Path

CATALOG = json.loads((Path(__file__).parent / "catalog.json").read_text(encoding="utf-8"))
"""raptaboard's own list of widgets, containers and Stream Deck models."""

_WIDGETS = {name: w for w in CATALOG["widgets"] for name in [w["name"], *w["also"]]}
_COMMON = {*CATALOG["common_settings"], *CATALOG["deck"]["settings"]}

DECKS = {m["model"]: (m["columns"], m["rows"]) for m in CATALOG["deck"]["models"]}
"""Each Stream Deck model's keys as (columns, rows), such as ``DECKS["mk2"] == (5, 3)``."""


class PageError(ValueError):
    """A page that can't be made as written. The message says what to change."""


def _hint(name: str, names: Iterable[str]) -> str:
    close = difflib.get_close_matches(name, list(names), n=1)
    return f" Did you mean {close[0]!r}?" if close else ""


def is_plugin(kind: str) -> bool:
    """Whether a widget type comes from a raptaboard plugin, which the catalog can't check."""
    return kind.startswith("plugin:")


def check_type(kind: str) -> None:
    """Check that raptaboard has this widget type.

    Args:
        kind: The type's name, such as ``"Radial Gauge"``.

    Raises:
        PageError: If there is no such widget.
    """
    if not is_plugin(kind) and kind not in _WIDGETS:
        raise PageError(f"raptaboard has no widget {kind!r}.{_hint(kind, _WIDGETS)}")


def needs_topic(kind: str) -> bool:
    """Whether this widget shows a topic (a Label doesn't)."""
    return is_plugin(kind) or _WIDGETS[kind]["needs_topic"]


def check_settings(kind: str, settings: Iterable[str]) -> None:
    """Check that every setting is one this widget has.

    Args:
        kind: The widget's type.
        settings: The settings' names, as in a layout file.

    Raises:
        PageError: For the first setting the widget doesn't have.
    """
    if is_plugin(kind):
        return
    known = {*_WIDGETS[kind]["settings"], *_COMMON}
    for name in settings:
        if name not in known:
            raise PageError(f"{kind} has no setting {name!r}.{_hint(name, known)}")


def check_data_type(kind: str, data_type: str) -> None:
    """Check that a widget can show this type of topic.

    Args:
        kind: The widget's type.
        data_type: The topic's type, such as ``"double"`` or ``"struct:Pose2d"``.

    Raises:
        PageError: If the widget can't show it.
    """
    if is_plugin(kind):
        return
    types = _WIDGETS[kind]["topic_types"]
    any_struct = "struct:*[]" if data_type.endswith("[]") else "struct:*"
    if data_type in types or (data_type.startswith("struct:") and any_struct in types):
        return
    raise PageError(f"{kind} can't show a {data_type} topic, only: {', '.join(types) or 'a table'}.")
