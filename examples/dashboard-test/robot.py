"""Dashboard test robot: publishes moving test topics for dashboard development.

Run it in the simulator and point a dashboard (raptaboard, Elastic,
AdvantageScope) at it. It runs on the RobotPy 2027 beta (``pyproject.toml``),
newer than the main robot's alpha (``requirements.txt`` here says why), so
give it a Python 3.15 environment of its own::

    cd examples/dashboard-test
    python3.15 -m venv .venv-beta
    .venv-beta/bin/pip install --pre -r requirements.txt
    .venv-beta/bin/python -m robotpy sim

Everything it publishes is described in :mod:`dashboard_test_topics`. Its
alerts also go to a pretend SystemCore alerts server on port 6810
(:mod:`fake_systemcore_alerts`), as the simulator has none, and it streams
pretend cameras (:mod:`sim_cameras`), one over WebRTC too. Its checkout
checklists (:mod:`sample_checklists`) are for raptaboard's checklist screen:
one is suggested each time the robot is disabled after being enabled. It has
no drivetrain and no hardware, so it starts anywhere. Raptaboard's
``layouts/robot2027_sim.json`` is made for it.
"""

from pathlib import Path

import commands2
import wpilib

from dashboard_test_topics import DashboardTestTopics
from fake_systemcore_alerts import FakeSystemCoreAlerts
from sample_checklists import SampleCheckout
from sim_cameras import SimCameras


class MyRobot(wpilib.TimedRobot):
    """Publishes the ``/DashTest/`` topics every loop."""

    def __init__(self) -> None:
        super().__init__()
        self.topics = DashboardTestTopics()
        self.systemcore = FakeSystemCoreAlerts.serve(self.topics.alerts())
        self.cameras = SimCameras.start(self.topics.fuel_spots)
        self.checkout = SampleCheckout(Path(__file__).parent / "cache" / "checkout")

    def robot_periodic(self) -> None:
        now_s = wpilib.Timer.get_timestamp()
        self.topics.periodic(now_s)
        robot, *others = self.topics.fleet_poses
        self.cameras.periodic(now_s, robot, others)
        commands2.CommandScheduler.get_instance().run()
        self.systemcore.periodic()
        self.checkout.periodic(enabled=self.is_enabled(), connected=wpilib.RobotState.is_ds_attached())
