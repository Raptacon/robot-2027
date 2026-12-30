"""
The widgets a page is made of: one short function for each common one.

Every function takes the topic first, and these by name:

- ``title``: the text above it. Left out, it is the last part of the topic.
- ``size``: (columns, rows) in grid cells. Left out, each widget has its own.
- ``at``: (column, row) to place it by hand, counted from 0 at the top left.
- any other raptaboard setting, by its layout file name (``unit="deg"``).

Colors are written like ``"#FF8800"``.

:func:`widget` makes any other type, plugins' too.

Example:
    >>> from raptaboard_robot.widgets import gauge, widget
    >>> gauge("/Telemetry/Flywheel/rpm", 0, 6000).title
    'rpm'
    >>> widget("Battery", "/Telemetry/Power/volts", low_below=11.0).settings["low_below"]
    11.0
"""

import json
import re
from dataclasses import dataclass, field as dataclass_field
from typing import Any

from raptaboard_robot import catalog
from raptaboard_robot.catalog import PageError

_SIZES = {
    "Graph": (4, 3),
    "Radial Gauge": (2, 2),
    "Number Slider": (3, 1),
    "PIDController": (4, 2),
    "Command": (2, 1),
    "Camera Stream": (4, 3),
    "Field": (6, 3),
    "Alerts": (4, 2),
    "Driver Station": (3, 2),
    "SwerveDrive": (3, 3),
    "Mechanism2d": (3, 3),
    "Table": (4, 2),
    "Text Display": (2, 1),
    "Label": (2, 1),
}


@dataclass(frozen=True)
class Widget:
    """One widget on a page. Make it with the functions below, not directly.

    Attributes:
        kind: raptaboard's name for the widget, such as ``"Graph"``.
        title: The text above it (a Label's text).
        settings: Its settings, as a layout file has them.
        size: (columns, rows) in grid cells or Stream Deck keys, or ``None`` for the usual size.
        at: (column, row) of its top left corner, or ``None`` to be placed in order.
        optional: On a Stream Deck, leave it off if the deck is too small.
        children: A Group's or List Layout's widgets, as a layout file has them. ``None`` for any other widget.
    """

    kind: str
    title: str
    settings: dict[str, Any] = dataclass_field(default_factory=dict)
    size: tuple[float, float] | None = None
    at: tuple[float, float] | None = None
    optional: bool = False
    children: list[dict[str, Any]] | None = None

    def page_size(self) -> tuple[float, float]:
        """Its size on a page, (columns, rows) in grid cells."""
        return self.size or _SIZES.get(self.kind, (1, 1))

    def key_size(self) -> tuple[float, float]:
        """Its size on a Stream Deck, (columns, rows) in keys: one key unless ``size`` was given."""
        return self.size or (1, 1)


def _color(name: str, value: Any) -> Any:
    # Layout files hold a color as one number: opaque, then red, green, blue.
    if name.endswith("color") and isinstance(value, str) and re.fullmatch(r"#[0-9a-fA-F]{6}", value):
        return 0xFF000000 | int(value[1:], 16)
    return value


def _title_of(topic: str) -> str:
    parts = [p for p in topic.split("/") if p]
    # A chooser's pick is one step down, in "tune" or "value".
    if len(parts) > 1 and parts[-1] in ("tune", "value"):
        parts.pop()
    return parts[-1]


def check_topic(topic: str) -> str:
    """Check that a topic is a full path, and return it.

    Raises:
        PageError: If it doesn't start with ``/`` or has no name.
    """
    if not topic.startswith("/") or not topic.strip("/"):
        raise PageError(f"Topic {topic!r} must be a full path, such as '/Telemetry/Flywheel/rpm'.")
    return topic


def widget(
    kind: str,
    topic: str | None = None,
    *,
    title: str | None = None,
    size: tuple[float, float] | None = None,
    at: tuple[float, float] | None = None,
    optional: bool = False,
    data_type: str | None = None,
    **settings: Any,
) -> Widget:
    """Any raptaboard widget, by its name.

    Args:
        kind: Its name, such as ``"Battery"``, or ``"plugin:<name>"``.
        topic: The full path of the topic or table it shows. A Label has none.
        title: The text above it.
        size: (columns, rows) in grid cells.
        at: (column, row) to place it by hand.
        optional: On a Stream Deck, leave it off if the deck is too small.
        data_type: The topic's type, such as ``"double"``.
        settings: Its other settings, by their layout file names.

    Returns:
        The widget, to put on a page.

    Raises:
        PageError: If raptaboard has no such widget or setting, or it can't show that type.
    """
    catalog.check_type(kind)
    catalog.check_settings(kind, settings)
    if data_type is not None:
        catalog.check_data_type(kind, data_type)
    if topic is None and catalog.needs_topic(kind):
        raise PageError(f"{kind} needs a topic.")
    if topic is not None and not catalog.needs_topic(kind):
        raise PageError(f"{kind} doesn't show a topic.")
    if size is not None and (size[0] <= 0 or size[1] <= 0):
        raise PageError(f"{kind}: size {size} must be more than 0 each way.")
    if at is not None and (at[0] < 0 or at[1] < 0):
        raise PageError(f"{kind}: at {at} can't be less than 0.")

    properties: dict[str, Any] = {}
    if topic is not None:
        properties["topic"] = check_topic(topic)
        properties["period"] = 0.06
    if data_type is not None:
        properties["data_type"] = data_type
    properties.update({name: _color(name, value) for name, value in settings.items()})
    try:
        json.dumps(properties, allow_nan=False)
    except (TypeError, ValueError) as error:
        raise PageError(f"{kind}: a setting can't be saved in a layout file: {error}") from error
    if title is None:
        title = _title_of(topic) if topic else kind
    return Widget(kind, title, properties, size, at, optional)


def _range(kind: str, low: float, high: float) -> None:
    if not low < high:
        raise PageError(f"{kind}: the low end ({low}) must be less than the high end ({high}).")


def label(words: str, **options: Any) -> Widget:
    """Fixed text, such as a heading or an instruction. It shows no topic.

    Args:
        words: The text. It is drawn as large as fits.
        options: ``size``, ``at`` and settings, such as ``background_color="#224466"``.
    """
    return widget("Label", title=words, **options)


def text(topic: str, **options: Any) -> Widget:
    """A topic's value as text: a string, a number or a boolean."""
    return widget("Text Display", topic, **options)


def number(
    topic: str, decimals: int = 2, unit: str | None = None, show_in: str | None = None, **options: Any
) -> Widget:
    """A number as text.

    Args:
        topic: The topic, a number.
        decimals: How many digits after the point.
        unit: The topic's own unit, such as ``"rad"``, shown after the number.
        show_in: Another unit to show it in, such as ``"deg"``. Needs ``unit``.
        options: ``title``, ``size``, ``at`` and settings.
    """
    if show_in is not None and unit is None:
        raise PageError("number: show_in needs the topic's own unit too, such as unit='rad'.")
    if unit is not None:
        options.update(unit=unit, show_unit=True)
    if show_in is not None:
        options["convert"] = {"from": unit, "to": show_in}
    return widget("Text Display", topic, **{"data_type": "double", "decimal_places": decimals, **options})


def table(topic: str, data_type: str = "string", **options: Any) -> Widget:
    """Rows and columns, for results such as every module's offset. Needs raptaboard 0.8.0.

    Args:
        topic: Text as CSV, whose first line names the columns, or an array of structs (a row for each).
        data_type: The topic's type: ``"string"`` for CSV, or such as ``"struct:Pose2d[]"``.
        options: ``title``, ``size``, ``at`` and settings, such as ``grid_lines=True`` for lines between the
            cells, ``stripe_columns=True`` to color every other column, and ``stripe_rows=False`` for plain rows.

    Example:
        >>> offsets = {"Front left": 0.1213, "Front right": -0.3052}
        >>> csv = "\\n".join(["Module,Offset (rot)", *(f"{name},{turns}" for name, turns in offsets.items())])
        >>> csv.splitlines()[1]
        'Front left,0.1213'
        >>> table("/Telemetry/Offsets", title="Offsets").kind
        'Table'
    """
    return widget("Table", topic, **{"data_type": data_type, **options})


def light(topic: str, **options: Any) -> Widget:
    """A box that is green while a boolean is true and red while it is false."""
    return widget("Boolean Box", topic, **{"data_type": "boolean", **options})


def switch(topic: str, **options: Any) -> Widget:
    """An on/off switch for a boolean the robot reads."""
    return widget("Toggle Switch", topic, **{"data_type": "boolean", **options})


def toggle_button(topic: str, **options: Any) -> Widget:
    """A button that turns a boolean on and off.

    For a button that starts something, use it with a boolean the robot puts
    back to false, as ``utils/dashboard.py``'s ``button`` does.
    """
    return widget("Toggle Button", topic, **{"data_type": "boolean", **options})


def slider(topic: str, low: float, high: float, **options: Any) -> Widget:
    """A slider that sets a number.

    Args:
        topic: The topic to set. A tunable's is ``/Tunables/<its name>``.
        low: The value at the left end.
        high: The value at the right end.
        options: ``title``, ``size``, ``at`` and settings, such as ``step=50``.
    """
    _range("slider", low, high)
    return widget("Number Slider", topic, **{"data_type": "double", "min_value": low, "max_value": high, **options})


def gauge(topic: str, low: float, high: float, **options: Any) -> Widget:
    """A round gauge.

    Args:
        topic: The topic, a number.
        low: The value at the start of the dial.
        high: The value at the end of the dial.
        options: ``title``, ``size``, ``at`` and settings.
    """
    _range("gauge", low, high)
    return widget("Radial Gauge", topic, **{"data_type": "double", "min_value": low, "max_value": high, **options})


def heading(topic: str, clockwise: bool = False, **options: Any) -> Widget:
    """A dial with a robot on it that turns to face an angle, with 0 straight up.

    The angle shown is from 0 to 360 degrees, so a full turn reads 0 again. Add
    a :func:`number` if it matters how many turns were made.

    Args:
        topic: The topic, a number of degrees.
        clockwise: Whether a bigger angle is further clockwise. WPILib's
            angles count counterclockwise, but some gyros count clockwise.
        options: ``title``, ``size`` and ``at``.
    """
    return widget("Gyro", topic, **{"data_type": "double", "counter_clockwise_positive": not clockwise, **options})


@dataclass(frozen=True)
class Line:
    """One line on a graph. Make it with :func:`line`."""

    topic: str
    name: str | None = None
    color: str | None = None


def line(topic: str, name: str | None = None, color: str | None = None) -> Line:
    """One line on a :func:`graph`, with a name or color of its own.

    Args:
        topic: The topic, a number.
        name: Its name in the graph's legend.
        color: Its color, such as ``"#FF8800"``.
    """
    return Line(check_topic(topic), name, color)


def graph(*lines: str | Line, **options: Any) -> Widget:
    """A graph over time of one topic or more.

    Args:
        lines: The topics, as text or made with :func:`line`. raptaboard names
            the first one after its topic, so only the others can have a name.
        options: ``title``, ``size``, ``at`` and settings, such as
            ``time_displayed=10.0`` (seconds shown).
    """
    if not lines:
        raise PageError("graph needs at least one topic.")
    first, *others = [each if isinstance(each, Line) else line(each) for each in lines]
    if first.name:
        raise PageError(f"graph: the first line can't have a name ({first.name!r}); raptaboard uses its topic's.")
    if first.color:
        options.setdefault("color", first.color)
    if others:
        options["series"] = [
            {
                "topic": each.topic,
                "data_type": "double",
                **({"name": each.name} if each.name else {}),
                **({"color": _color("color", each.color)} if each.color else {}),
            }
            for each in others
        ]
    return widget("Graph", first.topic, **{"data_type": "double", **options})


def pid(table: str, allow_control: bool = False, **options: Any) -> Widget:
    """A PID controller's gains, setpoint, measurement and graph.

    Args:
        table: The controller's table, such as ``"/Tunables/Flywheel/pid"``.
        allow_control: Whether the gains and setpoint can be changed from the page.
        options: ``title``, ``size``, ``at`` and settings.
    """
    return widget("PIDController", table, allow_control=allow_control, **options)


def command(table: str, allow_control: bool = False, **options: Any) -> Widget:
    """A command and whether it is running.

    Args:
        table: The command's table, such as ``"/Tunables/Intake/Run"``.
        allow_control: Whether a click starts and stops it.
        options: ``title``, ``size``, ``at`` and settings.
    """
    return widget("Command", table, allow_control=allow_control, **options)


def camera(name: str, **options: Any) -> Widget:
    """A camera's picture.

    Args:
        name: The camera's name, such as ``"Front Camera"``.
        options: ``title``, ``size``, ``at`` and settings, such as ``fps=15``.
    """
    return widget("Camera Stream", f"/CameraPublisher/{name}", **options)


def field(topic: str, **options: Any) -> Widget:
    """The field, with the robot on it.

    Args:
        topic: The robot's pose (a ``Pose2d`` or ``Pose3d``), or a ``Field2d`` table.
        options: ``title``, ``size``, ``at`` and settings.
    """
    return widget("Field", topic, **options)
