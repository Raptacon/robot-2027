"""Dashboard test robot: publishes moving test topics for dashboard development.

Run it in the simulator and point a dashboard (raptaboard, Elastic,
AdvantageScope) at it. The main robot's Python environment runs it too, with
a few more libraries (``requirements.txt`` here)::

    pip install --pre -r requirements.txt -r examples/dashboard-test/requirements.txt
    cd examples/dashboard-test
    python -m robotpy sim

Everything it publishes is described in :mod:`dashboard_test_topics`. Its
alerts also go to a pretend SystemCore alerts server on port 6810
(:mod:`fake_systemcore_alerts`), as the simulator has none, and it streams
pretend cameras (:mod:`sim_cameras`), one over WebRTC too. Its checkout
checklists (:mod:`sample_checklists`) are for raptaboard's checklist screen:
one is suggested each time the robot is disabled after being enabled. Its
menus at the top of raptaboard's window (:mod:`sample_menus`) come and go with
the robot's mode. It has
no drivetrain and no hardware, so it starts anywhere. Raptaboard's
``layouts/robot2027_sim.json`` is made for it.
"""

import commands2
import wpilib
from raptaboardlib import Raptaboard

from dashboard_test_topics import DashboardTestTopics
from fake_systemcore_alerts import FakeSystemCoreAlerts
from sample_checklists import SampleCheckout
from sample_menus import SampleMenus
from sim_cameras import SimCameras


class MyRobot(wpilib.TimedRobot):
    """Publishes the ``/DashTest/`` topics every loop."""

    def __init__(self) -> None:
        super().__init__()
        self.topics = DashboardTestTopics()
        self.systemcore = FakeSystemCoreAlerts.serve(self.topics.alerts())
        self.cameras = SimCameras.start(self.topics.fuel_spots)
        self.rb = Raptaboard()
        self.checkout = SampleCheckout(self.rb)
        self.menus = SampleMenus(self.rb)

    def robot_periodic(self) -> None:
        now_s = wpilib.Timer.get_timestamp()
        self.topics.periodic(now_s)
        robot, *others = self.topics.fleet_poses
        self.cameras.periodic(now_s, robot, others)
        commands2.CommandScheduler.get_instance().run()
        self.systemcore.periodic()
        self.checkout.periodic(enabled=self.is_enabled(), connected=wpilib.RobotState.is_ds_attached())
        self.menus.periodic(enabled=self.is_enabled(), utility=self.is_utility())
        self.rb.update()
