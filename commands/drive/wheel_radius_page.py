"""
The dashboard page for the wheel radius test.

It shows how far the robot has turned, each wheel's radius as it is
measured, and the result next to the number in the robot's config file. The
test itself is ``WheelRadiusCharacterization`` in
``commands/drive/characterization.py``.

It's one of raptaboard's Robot pages (from version 0.8.0), but only while
"Wheel radius" is picked on the Characterization chooser in Utility mode:
the chooser publishes it and takes it back. To see it without a robot, write
it to a file and open that file::

    python -m commands.drive.wheel_radius_page wheel-radius.json

The page only shows numbers. The test is run from the controller, by holding A.

Example:
    >>> from commands.drive.wheel_radius_page import wheel_radius_page
    >>> page = wheel_radius_page(["frontLeft", "frontRight"])
    >>> page.title
    'Wheel radius'
"""

import sys
from collections.abc import Sequence

from raptaboard_robot import Page, gauge, graph, label, line, number, text

RESULTS = "/Telemetry/Characterization/WheelRadius"
"""Where the test writes its readings (``commands/drive/characterization.py``)."""


def wheel_radius_page(corners: Sequence[str]) -> Page:
    """Build the page.

    Args:
        corners: The corners' names, such as ``"frontLeft"``, in the order to show them.

    Returns:
        The page, for ``CharacterizationChooser.add`` or to save.
    """
    first, *others = [f"{RESULTS}/{corner}_m" for corner in corners]
    page = Page("wheel-radius", "Wheel radius")
    page.row(
        label("On carpet: enable Utility, hold A until it stops", size=(4, 1)),
        text(f"{RESULTS}/status", title="Status", size=(5, 1)),
    )
    page.row(
        gauge(f"{RESULTS}/turned_deg", 0, 360, title="Turned (degrees)", size=(2, 2)),
        graph(
            first,
            *[line(topic, corner) for topic, corner in zip(others, corners[1:])],
            title="Each wheel's radius (m): the lines should level out and agree",
            size=(5, 2),
            time_displayed=30.0,
        ),
        number(f"{RESULTS}/radius_m", 5, unit="m", title="Measured", size=(2, 1), at=(7, 1)),
        number(f"{RESULTS}/config_m", 5, unit="m", title="In the config file", size=(2, 1), at=(7, 2)),
    )
    page.row(*[number(f"{RESULTS}/{corner}_m", 5, unit="m", title=corner, size=(2, 1)) for corner in corners])
    return page


if __name__ == "__main__":
    from config.loader import load_robot_config

    if len(sys.argv) != 2:
        sys.exit("Usage: python -m commands.drive.wheel_radius_page <file to write>")
    wheel_radius_page([corner.name for corner in load_robot_config().corners]).save(sys.argv[1])
    print(f"Wrote {sys.argv[1]}. Open it in raptaboard.")
