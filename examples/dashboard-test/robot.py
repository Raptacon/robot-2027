"""Dashboard test robot: publishes moving test topics for dashboard development.

Run it in the simulator and point a dashboard (raptaboard, Elastic,
AdvantageScope) at it. It runs on the RobotPy 2027 beta (``pyproject.toml``),
newer than the main robot's alpha (the vendor libraries have no beta builds
yet), so give it a Python 3.15 environment of its own::

    cd examples/dashboard-test
    python3.15 -m venv .venv-beta
    .venv-beta/bin/pip install --pre "robotpy[all]==2027.1.0b1"
    .venv-beta/bin/python -m robotpy sim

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
