"""
Stream Deck keys for a page.

Put them on a page with ``page.deck(...)``, the most important first. The
builder arranges them for every Stream Deck model. Any widget can also be a
key, such as a :func:`~raptaboard_robot.widgets.gauge`.

A key only sets a value on the robot. Robot code decides what to do with it,
so keep checks such as "only while enabled" there.

Example:
    >>> from raptaboard_robot.deck import choices, step
    >>> [key.title for key in choices("/Tunables/Arm/level", {"Low": 0, "High": 2})]
    ['Low', 'High']
    >>> step("/Tunables/Arm/level", -1).title
    '-1'
"""

from typing import Any

from raptaboard_robot.catalog import PageError
from raptaboard_robot.widgets import Widget, check_topic, label, light

Value = bool | int | float | str
"""What a key can write."""


def _action(kind: str, topic: str, **details: Any) -> dict[str, Any]:
    return {"kind": kind, "topic": check_topic(topic), **details}


def choices(topic: str, values: dict[str, Value], **options: Any) -> list[Widget]:
    """One key per choice, lit while the topic holds its value.

    Args:
        topic: The topic the keys set.
        values: Each key's name and the value it writes, such as ``{"Off": 0, "Fast": 4000}``.
        options: Settings for every key.
    """
    if not values:
        raise PageError("choices needs at least one value.")
    return [label(name, deck_action=_action("radio", topic, value=v), **options) for name, v in values.items()]


def set_key(topic: str, value: Value, name: str, **options: Any) -> Widget:
    """A key that writes one value.

    Args:
        topic: The topic to set.
        value: What a press writes.
        name: The key's text.
        options: Settings for the key.
    """
    return label(name, deck_action=_action("set", topic, value=value), **options)


def step(
    topic: str, by: float, low: float | None = None, high: float | None = None, name: str | None = None, **options: Any
) -> Widget:
    """A key that adds to a number.

    Args:
        topic: The topic to change.
        by: How much a press adds. Less than 0 takes away.
        low: Never go below this.
        high: Never go above this.
        name: The key's text. Left out, it is the amount, such as ``+100``.
        options: Settings for the key.
    """
    if by == 0:
        raise PageError("step: a press must change the value, so 'by' can't be 0.")
    limits = {key: limit for key, limit in (("min", low), ("max", high)) if limit is not None}
    return label(name or f"{by:+g}", deck_action=_action("step", topic, by=by, **limits), **options)


def toggle_key(topic: str, name: str | None = None, **options: Any) -> Widget:
    """A key that turns a boolean on and off, and shows which it is.

    Args:
        topic: The boolean topic.
        name: The key's title.
        options: Settings for the key.
    """
    return light(topic, title=name, deck_action=_action("toggle", topic), **options)


def hold_key(topic: str, name: str | None = None, **options: Any) -> Widget:
    """A key that makes a boolean true while it is held.

    Letting go writes false, but that message can be lost if the connection
    drops. Don't run a motor from this alone: robot code must also stop it
    when the dashboard disconnects.

    Args:
        topic: The boolean topic.
        name: The key's title.
        options: Settings for the key.
    """
    return light(topic, title=name, deck_action=_action("momentary", topic), **options)
