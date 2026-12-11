"""
Which alliance we are on.

The driver station (or the FMS at an event) tells the robot whether it is
red or blue. Field-relative driving uses it: "forward" on the stick means
away from *our* alliance wall, which is +x on the field for blue and -x for
red (WPILib puts the field origin in the blue corner).

Example:
    >>> from utils.alliance import is_red_alliance
    >>> is_red_alliance()  # no driver station in this example, so blue
    False
"""

import wpilib


def is_red_alliance() -> bool:
    """Return ``True`` on the red alliance, ``False`` on blue or when the alliance isn't known yet.

    Before the driver station connects, the alliance is unknown. We treat
    that as blue, so the robot still drives sensibly on the practice field.
    """
    return wpilib.MatchState.get_alliance() == wpilib.Alliance.RED
