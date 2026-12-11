"""
The physics for ``robotpy sim`` (and the whole-robot tests).

``robot.py`` starts this in its ``simulation_init`` and calls it each loop from
``simulation_periodic`` (RobotPy 2027 no longer loads a physics file by
itself). The robot code runs exactly as on the real robot; this file moves the
simulated motors, wheels and sensors behind it (see :mod:`sim.swerve_physics`)
and draws the robot's true position on a ``Field`` widget on the dashboard.

Only ``robot.py``'s two simulation functions know this file exists; the
subsystems don't.

Example:
    Run the simulator, then open the ``Field`` widget (a dashboard Field on
    ``/Tunables/Field``, or the sim GUI's NetworkTables > Tunables > Field) to
    watch the robot drive:

    .. code-block:: bash

        python -m robotpy sim
"""

import wpilib

from sim.swerve_physics import SwervePhysics
from wpimath import Pose2d, Rotation2d


class PhysicsEngine:
    """Steps the swerve physics each simulator tick.

    Args:
        field: The ``Field2d`` to draw the robot's true position on (or ``None``).
        robot: The robot object ``robot.py`` built.
    """

    def __init__(self, field: wpilib.Field2d | None, robot) -> None:
        self.field = field
        self.swerve = SwervePhysics(robot.drivetrain)
        # For the whole-robot tests to check where the robot really went.
        # The robot code never reads it.
        robot.sim_physics = self.swerve

    def update_sim(self, now: float, tm_diff: float) -> None:
        """Move the simulated robot forward by ``tm_diff`` seconds.

        Args:
            now: Simulator time, seconds.
            tm_diff: Time since the last call, seconds (about 0.02).
        """
        self.swerve.step(tm_diff)
        pose = self.swerve.true_pose
        field = self.field
        if field is not None:
            field.set_robot_pose(Pose2d(pose.x_m, pose.y_m, Rotation2d(pose.heading_rad)))
