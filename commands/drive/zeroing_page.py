"""
The dashboard page for zeroing the swerve modules.

It has one row per corner (is its encoder connected, the raw reading, and
which way the code thinks the wheel points, and the new offset), then the
Calibrate button. How to calibrate is in
``commands/drive/calibrate_offsets.py``.

The new offsets are in degrees, as in the robot's config file: 12.5 goes in
as ``12.5 / 360.0``. The robot's log has all four lines ready to paste.

``robot.py`` publishes it, so it's one of raptaboard's Robot pages (from
version 0.8.0). To see it without a robot, write it to a file and open that file::

    python -m commands.drive.zeroing_page swerve-zeroing.json

The page only shows numbers and starts the calibration, which never moves a
motor. The steer motors are in brake mode, so the wheels are stiff to turn
by hand.

Example:
    >>> from commands.drive.zeroing_page import zeroing_page
    >>> page = zeroing_page(["frontLeft", "frontRight"])
    >>> page.title
    'Swerve zeroing'
"""

import sys
from collections.abc import Sequence

from raptaboard_robot import Page, label, light, number, set_key, text, toggle_button

MODULES = "/Telemetry/Drive/Module"
"""Where each module logs its readings (``subsystem/drivetrain/module.py``)."""

OFFSETS = "/Telemetry/Characterization/Offsets"
"""Where the calibration writes its results (``commands/drive/calibrate_offsets.py``)."""

CALIBRATE = "/Tunables/Characterization/Calibrate offsets"
"""The calibration's button (``commands/drive/bindings.py``)."""


def zeroing_page(corners: Sequence[str]) -> Page:
    """Build the page.

    Args:
        corners: The corners' names, such as ``"frontLeft"``, in the order to show them.

    Returns:
        The page, to save or add to.
    """
    page = Page("swerve-zeroing", "Swerve zeroing")
    page.row(label("Disabled, on blocks: point every wheel forward, bevel gears on the same side", size=(10, 1)))
    for corner in corners:
        module = f"{MODULES}/{corner}"
        page.row(
            label(corner),
            light(f"{module}/absEncoder/connected", title="Encoder"),
            number(f"{module}/absEncoder/raw_rot", unit="rot", show_in="deg", title="Raw"),
            number(f"{module}/absEncoder/angle_rad", unit="rad", show_in="deg", title="With today's offset"),
            number(f"{OFFSETS}/{corner}_rot", 4, unit="rot", show_in="deg", title="New offset", size=(3, 1)),
        )
    page.row(
        toggle_button(CALIBRATE, title="Calibrate", size=(2, 1)), text(f"{OFFSETS}/status", title="Result", size=(8, 1))
    )

    page.deck(
        set_key(CALIBRATE, True, "Calibrate"),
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
