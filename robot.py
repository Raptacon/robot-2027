#!/usr/bin/env python3

import inspect
import logging
import typing

import commands2
import telemetry
import tunables
import wpilib
from raptaboardlib import Raptaboard

from commands.drive.bindings import bind_driver_controls, bind_test_controls
from commands.drive.characterization_page import characterization_page
from commands.drive.zeroing_page import zeroing_page
from config.loader import load_robot_config
from subsystem.drivetrain.drivetrain import Drivetrain
from subsystem.drivetrain.drivetrain_hardware import build_drivetrain
from subsystem.drivetrain.io.module_io_spark import CAN_BUS
from subsystem.health import RobotHealth
from utils.code_version import publish_code_version
from utils.datalog_bridge import setup_logging
from utils.input import InputFactory
from utils.loop_timing import LoopTimer


class MyRobot(commands2.TimedCommandRobot):
    """
    Our default robot class, pass it to wpilib.run
    Command v2 robots are encouraged to inherit from TimedCommandRobot, which
    runs the command scheduler for you every loop.

    It sets up logging, loop timing and health telemetry, the driver
    controller, and the swerve drivetrain with teleop driving. In simulation
    the drivetrain runs on simulated IO; on the robot it uses the SPARK MAX,
    CANcoder and gyro IO. In test mode, holding A runs the test picked on
    the dashboard's Characterization chooser: the module check (wheels to 0,
    90 and 180 degrees) by default, or a SysId or calibration test.
    """

    # 20 ms default period (50 Hz)
    kDefaultPeriod: typing.ClassVar[float] = 20.0
    autonomousCommand: typing.Optional[commands2.Command] = None

    def __init__(self) -> None:

        self.__errorLogged = False
        self.__lastError = None
        self.__errorCaughtCount = 0

        self.__initFrameTiming()

        # Bridge Python logging -> wpilog + NT-controlled log level
        setup_logging()

        # Loop period in seconds (20 ms, 50 Hz)
        super().__init__(period=MyRobot.kDefaultPeriod / 1000)

        self.telemInit()

        # Pages and menus on the dashboard (raptaboard) go through this.
        self.rb = Raptaboard()

        # Controllers first: InputFactory must exist before any subsystem so
        # stick values are fresh when subsystems read them each loop.
        self.inputs = InputFactory(config_path="data/inputs/swerve_test_bot.yaml")

        self.health = RobotHealth(can_buses=[CAN_BUS])

        self.robot_config = load_robot_config()
        self.drivetrain = self.drivetrainInit()
        self.teleop = bind_driver_controls(self.inputs, self.drivetrain)
        # Test mode: hold A to run the test picked on the Characterization chooser.
        self.characterization = bind_test_controls(self.inputs, self.drivetrain, self.rb)
        # raptaboard's Robot pages. Neither moves anything: one picks a test and one shows the encoders.
        self.rb.add(characterization_page())
        self.rb.add(zeroing_page([corner.name for corner in self.robot_config.corners]))
        # On raptaboard's top row while disabled: which commit the robot has.
        publish_code_version(self.rb)

    def drivetrainInit(self) -> Drivetrain:
        """Build the drivetrain from the robot config's SPARK MAXes, CANcoders and gyro.

        The same code runs in the simulator: there the vendor libraries
        simulate the devices, and ``physics.py`` moves them (see ``simulation_start``).

        Returns:
            The :class:`Drivetrain`.
        """
        drivetrain = build_drivetrain(self.robot_config, loop_period_s=MyRobot.kDefaultPeriod / 1000)
        if self.is_real():
            self.startRevLogging()
        return drivetrain

    def telemInit(self) -> None:
        """Initialize data logging: NT logging, console, DS, and vendor loggers.

        WPILib DataLogManager auto-detects USB and falls back to
        /home/lvuser/logs.  REV also auto-detects USB.
        Logging is disabled in simulation to avoid junk files.
        """
        if self.is_simulation():
            return

        # WPILib data log (.wpilog), auto-uses USB if present
        wpilib.DataLogManager.start()
        wpilib.DataLogManager.log_network_tables(True)
        wpilib.DataLogManager.log_console_output(True)
        wpilib.DriverStation.start_data_log(wpilib.DataLogManager.get_log())

        # REV status logging (.revlog files)
        from rev import StatusLogger

        StatusLogger.start()

    def startRevLogging(self) -> None:
        """Log every SPARK MAX's CAN data to the wpilog with URCL, named by corner.

        AdvantageScope shows these as ``frontLeft drive`` and so on, which
        is what you want when checking currents and SysId runs. URCL has no
        RobotPy 2027 build yet, so this is skipped there.
        """
        try:
            from urcl import URCL
        except ImportError:
            logging.warning("URCL not installed; SPARK MAX CAN data won't be logged")
            return
        aliases = {}
        for corner in self.robot_config.corners:
            aliases[corner.drive_can_id] = f"{corner.name} drive"
            aliases[corner.steer_can_id] = f"{corner.name} steer"
        URCL.start(aliases, wpilib.DataLogManager.get_log())

    def robot_periodic(self) -> None:
        self.rb.update()
        self.__frameTimingPeriodic()

    def simulation_start(self) -> None:
        """Simulation only: start the physics that moves the simulated motors, wheels and sensors."""
        from physics import PERIOD_S, PhysicsEngine
        from sim.real_time import follow_the_real_clock
        from utils.sim.sdl2_controller_bridge import start_controller_bridge

        start_controller_bridge()  # a Mac's Xbox or PlayStation controller (does nothing elsewhere)
        self.sim_field = wpilib.Field2d()
        tunables.publish("Field", self.sim_field)
        self.sim_engine = PhysicsEngine(self.sim_field, self)
        # Oftener than the robot's own 20 ms loop, as the real motors don't wait for it.
        self.add_periodic(self.sim_engine.update_sim, PERIOD_S)
        follow_the_real_clock()  # until REV fixes its simulator

    def disabled_start(self) -> None:
        """This function is called once each time the robot enters Disabled mode."""
        self.__timing.reset_all()

    def disabled_periodic(self) -> None:
        """This function is called periodically when disabled"""
        self.__timing.start("userCode")

    def autonomous_start(self) -> None:
        self.__timing.reset_all()

    def autonomous_periodic(self) -> None:
        """This function is called periodically during autonomous"""
        self.__timing.start("userCode")

    def teleop_start(self) -> None:
        self.__timing.reset_all()

    def teleop_periodic(self) -> None:
        """This function is called periodically during operator control"""
        self.__timing.start("userCode")

    def utility_start(self) -> None:
        """Utility mode (was test mode): hold A to run the test picked on the Characterization chooser.

        Nothing moves until A is held, and letting go stops the test. B and
        the left bumper step through the chooser. See
        commands/drive/characterization.py for the tests.
        """
        self.__timing.reset_all()

    def utility_end(self) -> None:
        self.characterization.stop()

    def utility_periodic(self) -> None:
        self.__timing.start("userCode")

    def __initFrameTiming(self):
        """Set up loop timing instrumentation.

        Wraps CommandScheduler.run() BEFORE super().__init__() captures it
        so the scheduler channel measures the real execution cost.
        """
        self.__timing = LoopTimer(budget_sec=MyRobot.kDefaultPeriod / 1000)
        self.__timing.add_channel("userCode")
        self.__timing.add_channel("scheduler")

        scheduler = commands2.CommandScheduler.get_instance()
        original_run = scheduler.run
        timing = self.__timing

        def _timed_run():
            timing.start("scheduler")
            original_run()
            timing.stop("scheduler")

        scheduler.run = _timed_run

    def __frameTimingPeriodic(self):
        """Stop the userCode channel and publish all timing stats."""
        self.__timing.stop("userCode")
        self.__timing.publish()

    def callAndCatch(self, func: typing.Callable[[], None]) -> None:
        """Run func, logging instead of crashing on hardware.

        Exceptions are re-raised in simulation so tests and CI catch them.
        """
        try:
            func()

            # if we returned, it didnt crash so clear the last error if it was set
            if self.__errorLogged and self.__lastError is not None:
                logging.info(f"Logged error cleared for: {str(self.__lastError)}")
                self.__errorLogged = False
                self.__lastError = None
        except Exception as e:
            self.__lastError = e
            name = inspect.currentframe().f_back.f_code.co_name
            if self.is_simulation():
                raise e

            self.__errorCaughtCount = self.__errorCaughtCount + 1
            telemetry.log("Code Crash Count", self.__errorCaughtCount)

            if not self.__errorLogged:
                logging.exception(f"(CRASH CATCH) {name} error: ")
                self.__errorLogged = True


if __name__ == "__main__":
    print("Please run python -m robotpy <args>")
    exit(1)
