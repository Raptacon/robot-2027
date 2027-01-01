"""Menus at the top of raptaboard's window that come and go with the robot's mode.

While disabled there's a menu of autos, a checkbox and which code the robot
has. In Utility mode there's a menu of tests in place of the autos. A real robot's
autos and tests would do the same. Picking one here changes nothing else.

To try it, run the sim and change the mode in its window.
"""

import tunables

from raptaboardlib import Raptaboard, checkbox, chooser, info


class SampleMenus:
    """Shows each menu while it's of use. Call :meth:`periodic` every loop.

    Args:
        rb: The robot's raptaboard.
    """

    def __init__(self, rb: Raptaboard) -> None:
        self._rb = rb
        self.quiet = tunables.add_boolean("DashTest/Quiet", False)

    def periodic(self, enabled: bool, utility: bool) -> None:
        """Show what's useful now. Adding one that's there already does nothing.

        Args:
            enabled: Whether the robot is enabled.
            utility: Whether it's in Utility mode, enabled or not.
        """
        if utility:
            self._rb.menu("Test", chooser("/Tunables/DashTest/Test mode"), hint="Pretend tests: nothing runs")
        else:
            self._rb.remove_menu("Test")
        if enabled or utility:
            self._rb.remove_menu("Auto")
        else:
            self._rb.menu("Auto", chooser("/Tunables/DashTest/Auto mode"), hint="Pretend autos: nothing runs")
        if enabled:
            self._rb.remove_menu("Quiet")
            self._rb.remove_menu("Battery")
        else:
            self._rb.menu("Quiet", checkbox("/Tunables/DashTest/Quiet"), hint="A checkbox to try: it does nothing")
            self._rb.menu("Battery", info("/DashTest/BatteryVoltage"), row=2)
