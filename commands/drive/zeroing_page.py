"""
The dashboard page for zeroing the swerve modules.

It has one row per corner (is its encoder connected, the raw reading, and
which way the code thinks the wheel points), then the Calibrate button. Beside
the rows are the new offsets, as the lines to paste into the robot's config
file, with a Copy button. How to calibrate is in
``commands/drive/calibrate_offsets.py``.

The angles are in degrees, and so are the offsets in the config file, written
as ``12.5 / 360.0``. The robot's log has the lines to paste too.

``robot.py`` publishes it, so it's one of raptaboard's Robot pages (from
version 0.8.0). To see it without a robot, write it to a file and open that file::

    python -m commands.drive.zeroing_page swerve-zeroing.json

The page only shows numbers and starts the calibration, which never moves a
motor. The **Loosen wheels** switch lets the steering turn freely by hand; it
turns itself off when the robot is enabled (``commands/drive/loosen_wheels.py``).

Example:
    >>> from commands.drive.zeroing_page import zeroing_page
    >>> page = zeroing_page(["frontLeft", "frontRight"])
    >>> page.title
    'Swerve zeroing'
"""

import sys
from collections.abc import Sequence

from raptaboard_robot import Page, label, light, number, set_key, switch, text, toggle_button, toggle_key

MODULES = "/Telemetry/Drive/Module"
"""Where each module logs its readings (``subsystem/drivetrain/module.py``)."""

OFFSETS = "/Telemetry/Characterization/Offsets"
"""Where the calibration writes its results (``commands/drive/calibrate_offsets.py``)."""

CALIBRATE = "/Tunables/Characterization/Calibrate offsets"
"""The calibration's button (``commands/drive/bindings.py``)."""

LOOSEN = "/Tunables/Characterization/Loosen wheels"
"""The switch that lets the steering turn freely (``commands/drive/bindings.py``)."""


def zeroing_page(corners: Sequence[str]) -> Page:
    """Build the page.

    Args:
        corners: The corners' names, such as ``"frontLeft"``, in the order to show them.

    Returns:
        The page, to save or add to.
    """
    page = Page("swerve-zeroing", "Swerve zeroing")
    page.row(
        label("Disabled, on blocks: point every wheel forward, bevel gears on the same side", size=(8, 1)),
        switch(LOOSEN, title="Loosen wheels", size=(2, 1)),
    )
    for corner in corners:
        module = f"{MODULES}/{corner}"
        page.row(
            label(corner),
            light(f"{module}/absEncoder/connected", title="Encoder"),
            number(f"{module}/absEncoder/raw_rot", unit="rot", show_in="deg", title="Raw"),
            number(f"{module}/absEncoder/angle_rad", unit="rad", show_in="deg", title="With today's offset"),
        )
    # Beside the corners' rows, as tall as all of them.
    lines = (3, len(corners))
    page.row(
        text(f"{OFFSETS}/python", title="New offsets, for the config file", copy_button=True, at=(7, 1), size=lines)
    )
    page.row(
        toggle_button(CALIBRATE, title="Calibrate", size=(2, 1)), text(f"{OFFSETS}/status", title="Result", size=(8, 1))
    )

    page.deck(
        set_key(CALIBRATE, True, "Calibrate"),
        toggle_key(LOOSEN, "Loosen"),
        *[
            number(f"{MODULES}/{corner}/absEncoder/angle_rad", 1, "rad", "deg", title=corner, optional=True)
            for corner in corners
        ],
    )
    return page


if __name__ == "__main__":
    from config.loader import load_robot_config

    if len(sys.argv) != 2:
        sys.exit("Usage: python -m commands.drive.zeroing_page <file to write>")
    zeroing_page([corner.name for corner in load_robot_config().corners]).save(sys.argv[1])
    print(f"Wrote {sys.argv[1]}. Open it in raptaboard.")
