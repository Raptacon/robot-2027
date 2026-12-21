"""Dashboard test robot: publishes moving test topics for dashboard development.

Run it in the simulator and point a dashboard (raptaboard, Elastic,
AdvantageScope) at it. It runs on the RobotPy 2027 beta (``pyproject.toml``),
newer than the main robot's alpha (``requirements.txt`` here says why), so
give it a Python 3.15 environment of its own::

    cd examples/dashboard-test
    python3.15 -m venv .venv-beta
    .venv-beta/bin/pip install --pre -r requirements.txt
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
