"""Menus at the top of raptaboard's window that come and go with the robot's mode.

While disabled there's a menu of autos, a checkbox and which code the robot
has. In Utility mode there's a menu of tests in place of the autos. A real robot's
autos and tests would do the same. Picking one here changes nothing else.

To try it, run the sim and change the mode in its window.
"""

import sys
from pathlib import Path

import tunables

# raptaboard_robot is in the repo's top folder. Last, so this example's own files come first.
sys.path.append(str(Path(__file__).parent.parent.parent))

from raptaboard_robot import checkbox, chooser, info, menu_add, menu_remove  # noqa: E402


class SampleMenus:
    """Shows each menu while it's of use. Call :meth:`periodic` every loop."""

    def __init__(self) -> None:
        self.quiet = tunables.add_boolean("DashTest/Quiet", False)

    def periodic(self, enabled: bool, utility: bool) -> None:
        """Show what's useful now. Adding one that's there already does nothing.

        Args:
            enabled: Whether the robot is enabled.
            utility: Whether it's in Utility mode, enabled or not.
        """
        if utility:
            menu_add("Test", chooser("/Tunables/DashTest/Test mode"), hint="Pretend tests: nothing runs")
        else:
            menu_remove("Test")
        if enabled or utility:
            menu_remove("Auto")
        else:
            menu_add("Auto", chooser("/Tunables/DashTest/Auto mode"), hint="Pretend autos: nothing runs")
        if enabled:
            menu_remove("Quiet")
            menu_remove("Battery")
        else:
            menu_add("Quiet", checkbox("/Tunables/DashTest/Quiet"), hint="A checkbox to try: it does nothing")
            menu_add("Battery", info("/DashTest/BatteryVoltage"), row=2)
