"""
The dashboard page for picking a swerve characterization test.

It has the Characterization chooser and how to run what's picked on it.
``robot.py`` publishes it, so it's always one of raptaboard's Robot pages.
A test with a page of its own, such as the wheel radius test, adds it beside this one while it's picked in Utility mode. The tests
are in ``commands/drive/characterization.py``.

To see it without a robot, write it to a file and open that file::

    python -m commands.drive.characterization_page characterization.json

Picking a test moves nothing. That takes Utility mode, enabled, and a person
holding A on the controller.

Example:
    >>> from commands.drive.characterization_page import characterization_page
    >>> [widget.title for widget, _ in characterization_page().placed][0]
    'Test to run'
"""

import sys

from wpilib import Gamepad

from raptaboardlib import Page, label, text, widget

CHOOSER = "/Tunables/Characterization"
"""The chooser (``utils/sysid/chooser.py``)."""

MODE = "/Telemetry/Health/DriverStation/mode"
"""The robot's mode now (``subsystem/health/driver_station.py``)."""

BLOCKS = ("Module check", "SysId steer", "Steer step test")
"""The tests to run with the robot on blocks. A new test goes here or in ``CARPET``."""

CARPET = ("SysId drive", "Drive feedforward", "Wheel radius")
"""The tests to run on carpet, with clear space: the robot drives or spins."""


def characterization_page() -> Page:
    """Build the page.

    Returns:
        The page, to add to raptaboard or save.
    """
    page = Page("characterization", "Characterization")
    page.row(widget("Dropdown Chooser", CHOOSER, title="Test to run", size=(9, 1)))
    page.row(
        label("On BLOCKS: " + ", ".join(BLOCKS), size=(4, 1), background_color="#1F3A4D"),
        label("On CARPET, clear space: " + ", ".join(CARPET), size=(5, 1), background_color="#4D3A1F"),
    )
    page.row(
        label("Switch to Utility and enable. Nothing moves yet", size=(3, 1)),
        text(MODE, title="The robot is in", size=(2, 1)),
        label("Hold A to run it. Let go to stop at once", size=(4, 1)),
    )
    # The buttons of data/inputs/swerve_test_bot.yaml. raptaboard only shows them.
    page.hint("Run the picked test", Gamepad.Button.FACE_DOWN, controller=0, name="driver", how="hold")
    page.hint("Next test", Gamepad.Button.FACE_RIGHT, controller=0, name="driver")
    page.hint("Previous test", Gamepad.Button.LEFT_BUMPER, controller=0, name="driver")
    return page


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("Usage: python -m commands.drive.characterization_page <file to write>")
    characterization_page().save(sys.argv[1])
    print(f"Wrote {sys.argv[1]}. Open it in raptaboard.")
