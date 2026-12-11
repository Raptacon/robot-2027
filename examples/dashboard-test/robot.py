"""Dashboard test robot: publishes moving test topics for dashboard development.

Run it in the simulator and point a dashboard (raptaboard, Elastic,
AdvantageScope) at it::

    cd examples/dashboard-test
    python -m robotpy sim

Everything it publishes is described in :mod:`dashboard_test_topics`. It has
no drivetrain and no hardware, so it starts anywhere. Raptaboard's
``layouts/robot2027_sim.json`` is made for it.
"""

import wpilib

from dashboard_test_topics import DashboardTestTopics


class MyRobot(wpilib.TimedRobot):
    """Publishes the ``/DashTest/`` topics every loop."""

    def __init__(self) -> None:
        super().__init__()
        self.topics = DashboardTestTopics()

    def robot_periodic(self) -> None:
        self.topics.periodic(wpilib.Timer.get_timestamp())
