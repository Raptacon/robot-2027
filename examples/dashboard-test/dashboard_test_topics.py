"""Test topics for dashboard development (simulation only).

Publishes moving structs and enum structs under ``/DashTest/`` so a
dashboard (raptaboard, Elastic, AdvantageScope) has something to decode.

Field positions are in WPILib 2027's field frame: the origin at the center of
the field on the floor, +X toward the blue alliance wall, +Y to the left
facing +X (meters). A dashboard showing them on a field uses that frame, not
2026's blue-corner one.

- ``OrbitPose`` (Pose2d): circles the field center once every ~6 s, facing
  along its path.
- ``OrbitPose3d`` (Pose3d): the same circle, bobbing up and down.
- ``BatteryVoltage`` (double): a battery resting near 12.6 V that sags
  to about 11.2 V for 2 s of every 8 (as if under load) and drains slowly
  (0.1 V a minute, back to full every 10 minutes), for a battery widget.
- ``CommandedSpeeds`` and ``MeasuredSpeeds`` (ChassisSpeeds, robot-relative):
  a scripted drive that goes forward and back, strafes and spins, and what a
  sluggish robot would do with it: the measured speeds lag 0.3 s behind and
  reach 90% of the speed and 80% of the spin, so a dashboard shows the gap.
  (The keyboard joystick can't spin the real sim drivetrain: rotation is on
  Xbox axis 4 and the keyboard joystick has three axes.)
- ``TumblePose`` (Pose3d): ``OrbitPose3d``'s place, yawing with it while
  it pitches (20 degrees each way) and rolls (15 degrees each way) back and
  forth, for a 3D pose view's axes.
- ``OrbitHeading`` (Rotation2d): ``OrbitPose``'s heading, for a gyro dial
  (counterclockwise, as WPILib counts).
- ``Gyro`` (a table with ``.type`` "Gyro" and ``Value``, as a Sendable
  gyro publishes): the same heading in degrees counted clockwise, as most
  gyros' ``getAngle`` counts, so a dashboard set to read it clockwise
  shows the same as ``OrbitHeading``.
- ``Fleet`` (Pose2d[]): three robots spaced evenly round the circle.
- ``OrbitPath`` (Pose2d[]): the orbit's circle, as a trajectory to draw.
- ``PathRobot`` (Pose2d): a robot following the paths below, up to 0.3 m off
  them, for a Field's trail (a trail needs the robot enabled in the sim).
- ``/PathPlanner/activePath`` (Pose2d[]) and ``/PathPlanner/targetPose``
  (Pose2d): what PathPlanner's library publishes while it follows a path,
  pretended here as it has no RobotPy 2027 build yet: half of ``OrbitPath``
  at a time, a new half each time it's driven, and ``OrbitPose``. Take these
  out once the real library is here.
- ``Fuel`` (Translation2d[]): balls lying on the field, a ring of them
  round the orbit (field positions).
- ``SeenFuel`` (Translation2d[]): the balls a front camera would see from
  ``OrbitPose`` (within 4 m and 35 degrees of straight ahead), relative to
  the robot (+X its front, +Y its left), as a camera reports them. Drawn
  relative to the robot, each should land on its ball in ``Fuel``.
- ``IntakeDeployed`` (boolean): out for 2 s of every 4, for a part drawn on
  the robot only while it's out.
- ``IntakeExtensionIn`` (double): how far the intake reaches, 0 to 12
  inches and back while it's out (inches, so a dashboard scales it).
- Reads ``/raptaboard/target`` (Pose2d) and ``/raptaboard/target_set``,
  the target a raptaboard Field sets with a click, and logs each new one.
- ``SeenTags`` (int[]): the 2026 field's AprilTags that Robot-2026's two
  cameras would see from ``OrbitPose``: in a camera's 70 degree FOV, within
  6 m, and facing it within 60 degrees (the camera visualizer's rules, in
  2D and without its line-of-sight check). The tags' places come from
  WPILib's layout in ``fields/2026-rebuilt-welded.json`` (see
  ``fields/README.md``).
- ``ModuleStates`` (SwerveModuleState[]): four modules spinning.
- ``CyclingMode`` (DashTestMode): an enum that steps every second through
  kIdle, kIntake, kShoot, kClimb and then 7, a value with no name, so a
  dashboard's fallback for unknown enum values gets exercised too.
- ``SelectedMode`` (DashTestMode): published once as kIntake and never
  overwritten, so a dashboard can change it later; the robot logs changes.
- ``Blink`` (boolean): flips every second, for a Boolean Box.
- ``Toggle`` (boolean): published once as false and never overwritten, for
  a dashboard's Toggle Switch or Toggle Button to change; the robot logs
  changes.
- ``ToggleEcho`` (boolean): set every loop to the ``Toggle`` value the robot
  read, so a dashboard can show that the robot really got its write.
- ``DashTest/Lift`` (logged with ``telemetry.log``): a WPILib Mechanism2d (3 by 2): an
  elevator rising and falling (0.4 to 1.2) with an arm on top swinging
  between -60 and 60 degrees, for a dashboard's Mechanism2d view.
- ``DashTest/Auto mode`` and
  ``DashTest/Test mode`` (under ``/Tunables/``): ``tunables.Selectable`` choosers, as a
  team would make for picking the auto routine (four options) and which
  test to run in test mode (two: Module check, Drive square), for a
  dashboard's Dropdown or Split Button Chooser or Enum Toggle. The robot
  shows the choice it accepted in ``selected/value``, a dashboard writes its
  pick to ``selected/tune``, and the robot logs the choice when it changes.
- ``ManualChooser``: a chooser made by hand from plain topics (no
  tunables, not under Tunables or SmartDashboard), to show a dashboard finds a
  chooser by its ``.type`` anywhere: ``.type`` ("String Chooser"),
  ``options``, ``default`` and ``active`` are published here, and the
  dashboard publishes ``selected``, which becomes ``active`` if it's an
  option; the robot logs changes.
- ``IntakeMode`` (string): a state robot code and dashboards both change.
  The robot steps it to the next of ``IntakeModeOptions`` (string[],
  published once) every 5 s, from whatever it is now, so a dashboard's
  change is picked up and carried on from; the robot logs each change.
- ``ShowCameras`` and ``SendNotification`` (boolean): set either to true to
  have the robot ask the dashboard for a tab, or send it a message, through
  Elastic's topics (:mod:`elastic_requests`); the robot sets it back.
- ``ShowPage`` (boolean): the same, to have the robot open its sample page
  (:mod:`sample_checklists`).
- ``CameraView`` (string): the camera view robot code wants a dashboard to
  show, a new one every 8 s: ``Front``, ``Front small``, ``Back``, ``Off``.
  What each means is up to the dashboard's own list of views.
- ``ArmLevel`` (int): published once as 0 and never overwritten, for an
  enum widget whose names (0 = Low, 1 = Mid, 2 = High) are listed in the
  dashboard; the robot logs changes.
- ``ModuleOffsets`` (string): made-up swerve module offsets as CSV, published once,
  for a table. Its last column has a comma in a cell.
- Alerts (WPILib ``Alert``, in the group ``Alerts``): a warning and an info
  that stay on, and an error that comes on for 3 s every 10 s, so a
  dashboard's Alerts widget shows a new error arriving and clearing; and a
  pretend Phoenix 6 fault in the group ``CTRE``, on while the battery sags
  below 11.5 V. SystemCore serves alerts from its own NT server on port 6810,
  which the simulator doesn't have: :meth:`DashboardTestTopics.alerts` lists
  them for robot.py's pretend one (``fake_systemcore_alerts.py``).
- Units: ``BatteryVoltage`` (``V``), ``IntakeExtensionIn`` (``in``) and
  ``Sine`` (``m``) carry a ``unit`` topic property, set by hand on plain
  topics as ``telemetry.log_unit`` sets it, for dashboards that show it.
- ``Setpoint`` (double): published once as 0.0 and never overwritten, for a
  dashboard's Number Slider to change; the robot logs changes.
- ``SetpointEcho`` (double): set every loop to the ``Setpoint`` value the
  robot read.
- Under ``/Telemetry/DashTest/`` (logged with ``telemetry.log`` every loop,
  as robot code logs WPILib's objects in 2027):

  - ``Field`` (a WPILib ``Field2d``): its ``Robot`` follows ``OrbitPose`` and
    its ``Fleet`` object is ``Fleet``'s three robots, each a ``struct:Pose2d[]``.
  - ``LiftPID`` (a ``PIDController``): an elevator following the Lift's
    setpoint, with gains, setpoint, measurement and error.
  - ``TurretPID`` (a ``ProfiledPIDController``): a turret (rad) turning to its
    ``goal``, which only a dashboard changes.
  - ``Driver`` (an ``XboxController`` on port 0, ``.type`` ``HID:Xbox``): its
    buttons and axes, moved by the sim GUI's joysticks.
  - ``CoDriver``: a pretend DualSense (:mod:`pretend_controller`) that moves
    its own sticks and presses its own buttons, one every half second.
  - ``Intake`` (a commands2 ``Subsystem``, which can only be logged): the
    command using it and its default command, ``IntakeIdle``.
  - ``LiftHeight`` (``m``), ``ShooterSpeed`` (``rpm``) and ``ArmAngle``
    (``deg``), logged with ``telemetry.log_unit``, which gives each topic its
    ``unit`` property: the Lift's elevator and arm, and a shooter spinning
    between 2000 and 4000 rpm every 6 s.
- Under ``/Tunables/DashTest/`` (published once with ``tunables.publish``, so
  the robot reads what a dashboard writes): ``IntakeIdle`` and ``IntakeRun``,
  a command that runs for 2 s of every 4 (while the intake is out), and
  ``Scheduler`` (the ``CommandScheduler``: the running commands' ids and
  names). Writing a command's ``running`` starts or cancels it, and writing
  ids to the scheduler's ``Cancel`` cancels those commands. Both commands run
  while disabled, so a dashboard shows them change without enabling.
  ``LiftPID`` and ``TurretPID`` are here too, by the names they're logged with,
  so a dashboard can change their gains (and the turret's goal, up to
  3 rad either way; the lift's setpoint follows the Lift).
- Under ``/CameraPublisher/``: ``Front Camera`` and ``Back Camera``,
  pretend cameras on the robot at ``OrbitPose``, streamed as a real robot's
  camera server does (:mod:`sim_cameras`; ``images/front-camera.jpg`` is a
  picture from one). ``Vision Camera`` is the front one with a box round each
  AprilTag it can make out (:mod:`sim_overlay`), and ``Front Camera (WebRTC)``
  the front one as H.264 video over WebRTC (:mod:`sim_webrtc`). Not made here:
  robot.py starts them.
- ``Seconds`` (int), ``Sine`` (double) and ``ModeName`` (string, the name of
  ``CyclingMode``'s mode): plain values for a Text Display.

DashTestMode is a hand-written struct (no wpimath type has an enum field)::

    enum {kIdle=0, kIntake=1, kShoot=2, kClimb=3} uint8 mode;
    enum {kOk=0, kWarn=1, kFault=-1} int8 health;
    double elapsed_s

Not for competition code: robot.py only creates this in simulation.
"""

from __future__ import annotations

import json
import logging
import math
import struct
from pathlib import Path

import commands2
import ntcore
import telemetry
import tunables
import wpilib
from wpimath import (
    PIDController,
    ProfiledPIDController,
    TrapezoidProfile,
    ChassisVelocities,
    Pose2d,
    Pose3d,
    Rotation2d,
    Rotation3d,
    SwerveModuleVelocity,
    Translation2d,
    Translation3d,
)
from wpiutil import Alert, Color8Bit

from elastic_requests import ElasticRequests
from pretend_controller import PretendController

PREFIX = "/DashTest/"
SPEEDS_LAG_S = 0.3
"""How far the scripted measured speeds lag behind the commanded ones (s)."""
SPEEDS_REACHED = 0.9
"""How much of the commanded speed the scripted measured speeds reach."""
SPIN_REACHED = 0.8
"""How much of the commanded spin the scripted measured speeds reach."""

# The field's center: the origin of WPILib 2027's field frame (meters).
CENTER = Translation2d(0.0, 0.0)
TAG_LAYOUT = Path(__file__).parent / "fields" / "2026-rebuilt-welded.json"
"""WPILib's 2026 field, whose ``field-tags`` are the AprilTags' places."""
ORBIT_RADIUS_M = 2.0
ORBIT_RATE_RAD_PER_S = 1.0

# Robot-2026's cameras (constants/robot_geometry.py): name, inches forward
# and left of the robot's center, which way it faces (degrees, 0 is
# forward, counterclockwise), and its horizontal FOV (degrees).
CAMERAS = [
    ("Side_Camera", -6.0, 12.0, 90.0, 70.0),
    ("Back_Camera", -9.0, 7.5, 180.0, 70.0),
]
TAG_RANGE_M = 6.0
TAG_FACING_DEG = 60.0
PATH_POINTS = 36
PATH_ERROR_M = 0.3
"""How far the pretend path-following robot strays from its path (m)."""
INTAKE_CYCLE_S = 4.0
INTAKE_OUT_S = 2.0
INTAKE_REACH_IN = 12.0
FUEL_COUNT = 10
FUEL_RING_M = 3.2
FUEL_VIEW_M = 4.0
FUEL_VIEW_DEG = 35.0

MODE_STRUCT = "DashTestMode"
MODE_SCHEMA = "enum {kIdle=0, kIntake=1, kShoot=2, kClimb=3} uint8 mode;enum {kOk=0, kWarn=1, kFault=-1} int8 health;double elapsed_s"
MODE_NAMES = {0: "kIdle", 1: "kIntake", 2: "kShoot", 3: "kClimb"}
# The cycle ends on 7, which has no name in the schema.
CYCLE = [0, 1, 2, 3, 7]
# Health follows the mode so both enum fields change: ok, ok, warn, fault, ok.
CYCLE_HEALTH = [0, 0, 1, -1, 0]
SELECTED_DEFAULT = 1  # kIntake
MANUAL_OPTIONS = ["Slow", "Medium", "Fast"]
MODULE_OFFSETS = """\
Module,Offset (rot),Last (rot),Result
Front left,0.1213,0.1209,ok
Front right,-0.3052,-0.3049,ok
Back left,0.4871,0.4412,"moved, check it"
Back right,-0.0127,-0.0131,ok
"""
"""CSV as robot code might send it: the first line names the columns."""

INTAKE_MODES = ["Stowed", "Intaking", "Shooting"]
INTAKE_STEP_S = 5.0
CAMERA_VIEWS = ["Front", "Front small", "Back", "Off"]
CAMERA_VIEW_S = 8.0
ALERT_CYCLE_S = 10.0
ALERT_ON_S = 3.0
SAG_ALERT_V = 11.5
"""The pretend CTRE fault is on while the scripted battery is below this (V)."""
INTAKE_RUN_S = 2.0
SHOOTER_RPM = (2000.0, 4000.0)
"""The pretend shooter's slowest and fastest speeds (rpm)."""
SHOOTER_CYCLE_S = 6.0
LIFT_PID_GAINS = (4.0, 0.0, 0.2)
"""The lift PIDController's P, I and D, for show (it moves a pretend elevator)."""
LIFT_LIMITS_M = (0.0, 2.0)
"""How far the pretend elevator can go, whatever gains a dashboard sets."""
TURRET_PID_GAINS = (6.0, 0.0, 0.1)
TURRET_LIMIT_RAD = 3.0
"""How far the pretend turret can turn either way."""
MANUAL_DEFAULT = "Medium"
CTRE_FAULT = 'TalonFX 3 ("rio") Fault_Undervoltage'
"""A pretend Phoenix 6 fault's name, in SystemCore's ``<Device> <id> ("<bus>") <Kind>`` form."""


def _move(position: float, speed: float, low: float, high: float) -> float:
    """Where something at ``position`` is one 20 ms loop later, kept from ``low`` to ``high``."""
    return min(max(position + speed * 0.02, low), high)


def pack_mode(mode: int, health: int, elapsed_s: float) -> bytes:
    """Pack one DashTestMode value: uint8, int8, double, little-endian, no padding."""
    return struct.pack("<Bbd", mode, health, elapsed_s)


def unpack_mode(data: bytes) -> tuple[int, int, float]:
    """Read back a DashTestMode value packed by :func:`pack_mode`."""
    return struct.unpack("<Bbd", bytes(data[:10]))


class DashboardTestTopics:
    """Publishes the ``/DashTest/`` topics; call :meth:`periodic` every loop."""

    def __init__(self, inst: ntcore.NetworkTableInstance | None = None) -> None:
        self.inst = inst or ntcore.NetworkTableInstance.get_default()
        inst = self.inst

        self.orbit = inst.get_struct_topic(PREFIX + "OrbitPose", Pose2d).publish()
        self.orbit3d = inst.get_struct_topic(PREFIX + "OrbitPose3d", Pose3d).publish()
        self.tumble = inst.get_struct_topic(PREFIX + "TumblePose", Pose3d).publish()
        self.battery = self._with_unit(inst.get_double_topic(PREFIX + "BatteryVoltage"), "V")
        self.commanded_speeds = inst.get_struct_topic(PREFIX + "CommandedSpeeds", ChassisVelocities).publish()
        self.measured_speeds = inst.get_struct_topic(PREFIX + "MeasuredSpeeds", ChassisVelocities).publish()
        self.orbit_heading = inst.get_struct_topic(PREFIX + "OrbitHeading", Rotation2d).publish()
        gyro = inst.get_table(PREFIX + "Gyro")
        self.gyro_type = gyro.get_string_topic(".type").publish()
        self.gyro_type.set("Gyro")
        self.gyro_value = gyro.get_double_topic("Value").publish()
        self.fleet = inst.get_struct_array_topic(PREFIX + "Fleet", Pose2d).publish()
        self.orbit_path = inst.get_struct_array_topic(PREFIX + "OrbitPath", Pose2d).publish()
        self.orbit_path.set([self._orbit_pose(i * 2 * math.pi / PATH_POINTS) for i in range(PATH_POINTS + 1)])
        self.path_robot = inst.get_struct_topic(PREFIX + "PathRobot", Pose2d).publish()
        self.active_path = inst.get_struct_array_topic("/PathPlanner/activePath", Pose2d).publish()
        self.path_target = inst.get_struct_topic("/PathPlanner/targetPose", Pose2d).publish()
        self._path_half: int | None = None
        self.seen_tags = inst.get_integer_array_topic(PREFIX + "SeenTags").publish()
        self.fuel_spots = [
            Translation2d(
                CENTER.x + FUEL_RING_M * math.cos(i * 2 * math.pi / FUEL_COUNT),
                CENTER.y + FUEL_RING_M * math.sin(i * 2 * math.pi / FUEL_COUNT),
            )
            for i in range(FUEL_COUNT)
        ]
        self.fuel = inst.get_struct_array_topic(PREFIX + "Fuel", Translation2d).publish()
        self.fuel.set(self.fuel_spots)
        self.seen_fuel = inst.get_struct_array_topic(PREFIX + "SeenFuel", Translation2d).publish()
        self.intake_deployed = inst.get_boolean_topic(PREFIX + "IntakeDeployed").publish()
        self.target_sub = inst.get_struct_topic("/raptaboard/target", Pose2d).subscribe(Pose2d())
        self.target_set_sub = inst.get_boolean_topic("/raptaboard/target_set").subscribe(False)
        self._last_target = None
        self.intake_extension = self._with_unit(inst.get_double_topic(PREFIX + "IntakeExtensionIn"), "in")
        self.tags = self._load_tags()
        self.modules = inst.get_struct_array_topic(PREFIX + "ModuleStates", SwerveModuleVelocity).publish()

        inst.add_schema("struct:" + MODE_STRUCT, "structschema", MODE_SCHEMA)
        self.cycling = inst.get_raw_topic(PREFIX + "CyclingMode").publish("struct:" + MODE_STRUCT)

        self.blink = inst.get_boolean_topic(PREFIX + "Blink").publish()
        self.seconds = inst.get_integer_topic(PREFIX + "Seconds").publish()
        self.sine = self._with_unit(inst.get_double_topic(PREFIX + "Sine"), "m")
        self.mode_name = inst.get_string_topic(PREFIX + "ModeName").publish()

        selected = inst.get_raw_topic(PREFIX + "SelectedMode")
        self.selected_pub = selected.publish("struct:" + MODE_STRUCT)
        self.selected_pub.set_default(pack_mode(SELECTED_DEFAULT, 0, 0.0))
        self.selected_sub = selected.subscribe("struct:" + MODE_STRUCT, b"")
        self._last_selected: bytes | None = None

        self.elastic = ElasticRequests(inst, PREFIX)
        toggle = inst.get_boolean_topic(PREFIX + "Toggle")
        self.toggle_pub = toggle.publish()
        self.toggle_pub.set_default(False)
        self.toggle_sub = toggle.subscribe(False)
        self.toggle_echo = inst.get_boolean_topic(PREFIX + "ToggleEcho").publish()
        self._last_toggle: bool | None = None

        setpoint = inst.get_double_topic(PREFIX + "Setpoint")
        self.setpoint_pub = setpoint.publish()
        self.setpoint_pub.set_default(0.0)
        self.setpoint_sub = setpoint.subscribe(0.0)
        self.setpoint_echo = inst.get_double_topic(PREFIX + "SetpointEcho").publish()
        self._last_setpoint: float | None = None

        # Choosers are tunables.Selectable in 2027 (SendableChooser is gone). Each shows
        # under /Tunables/<key>/ and, for older dashboards, as a "String Chooser" under
        # /SmartDashboard/<key>/.
        self.auto_chooser = self._chooser("DashTest/Auto mode", "Do nothing", ("Taxi", "Two piece", "Three piece"))
        self.test_chooser = self._chooser("DashTest/Test mode", "Module check", ("Drive square",))
        self.lift = wpilib.Mechanism2d(3.0, 2.0, Color8Bit(0, 0, 32))
        lift_base = self.lift.get_root("base", 1.5, 0.2)
        self.elevator = lift_base.append_ligament("elevator", 0.8, 90.0, 6.0, Color8Bit(255, 0, 0))
        self.arm = self.elevator.append_ligament("arm", 0.5, 0.0, 4.0, Color8Bit(0, 255, 0))
        telemetry.log("DashTest/Lift", self.lift)
        self._last_choices: tuple[str, str] | None = None

        # A chooser by hand: the same topics a SendableChooser publishes.
        # ".type" is an ordinary string topic; the leading dot only marks it
        # as metadata that dashboards hide.
        manual = inst.get_table(PREFIX + "ManualChooser")
        self.manual_type = manual.get_string_topic(".type").publish()
        self.manual_type.set("String Chooser")
        self.manual_options = manual.get_string_array_topic("options").publish()
        self.manual_options.set(MANUAL_OPTIONS)
        self.manual_default = manual.get_string_topic("default").publish()
        self.manual_default.set(MANUAL_DEFAULT)
        self.manual_active = manual.get_string_topic("active").publish()
        self.manual_active.set(MANUAL_DEFAULT)
        # Read only: the dashboard publishes "selected".
        self.manual_selected = manual.get_string_topic("selected").subscribe("")
        self.manual_choice = MANUAL_DEFAULT

        # Two-way state: published and read back, so the newest value wins
        # whether the robot or a dashboard set it.
        intake = inst.get_string_topic(PREFIX + "IntakeMode")
        self.intake_pub = intake.publish()
        self.intake_pub.set(INTAKE_MODES[0])
        self.intake_sub = intake.subscribe(INTAKE_MODES[0])
        self.camera_view = inst.get_string_topic(PREFIX + "CameraView").publish()
        self.intake_options = inst.get_string_array_topic(PREFIX + "IntakeModeOptions").publish()
        self.intake_options.set(INTAKE_MODES)
        self._intake_last = INTAKE_MODES[0]
        self._intake_next_step_s: float | None = None
        self.offsets_pub = inst.get_string_topic(PREFIX + "ModuleOffsets").publish()
        self.offsets_pub.set(MODULE_OFFSETS)
        arm = inst.get_integer_topic(PREFIX + "ArmLevel")
        self.arm_pub = arm.publish()
        self.arm_pub.set_default(0)
        self.arm_sub = arm.subscribe(0)
        self._arm_last = 0

        self.test_warning = Alert("dashtest_battery", "DashTest: battery is simulated", Alert.Level.MEDIUM)
        self.test_warning.set(True)
        self.test_info = Alert("dashtest_on", "DashTest: test topics are on", Alert.Level.LOW)
        self.test_info.set(True)
        self.test_error = Alert("dashtest_fault", "DashTest: pretend encoder fault (3 s every 10 s)", Alert.Level.HIGH)
        self.ctre_fault = Alert("CTRE", CTRE_FAULT, "Undervoltage", Alert.Level.HIGH)

        # WPILib objects logged with telemetry, as 2027 robot code does.
        self.field = wpilib.Field2d()
        self.lift_pid = PIDController(*LIFT_PID_GAINS)
        self.lift_height = 0.8
        # At most 2 rad/s and 4 rad/s^2.
        self.turret_pid = ProfiledPIDController(*TURRET_PID_GAINS, TrapezoidProfile.Constraints(2.0, 4.0))
        self.turret_angle = 0.0
        # Tunables too, by the names they're logged with, so a dashboard can change their gains.
        tunables.publish("DashTest/LiftPID", self.lift_pid)
        tunables.publish("DashTest/TurretPID", self.turret_pid)
        self.driver = wpilib.XboxController(0)
        self.co_driver = PretendController()
        self.intake = commands2.Subsystem()
        self.intake.set_name("Intake")
        self.intake_idle = (
            commands2.RunCommand(lambda: None, self.intake).ignoring_disable(True).with_name("IntakeIdle")
        )
        self.intake.set_default_command(self.intake_idle)
        self.intake_run = (
            commands2.RunCommand(lambda: None, self.intake)
            .with_timeout(INTAKE_RUN_S)
            .ignoring_disable(True)
            .with_name("IntakeRun")
        )
        self.scheduler = commands2.CommandScheduler.get_instance()
        # Tunables, not telemetry, so a dashboard can start and cancel them.
        tunables.publish("DashTest/IntakeRun", self.intake_run)
        tunables.publish("DashTest/IntakeIdle", self.intake_idle)
        tunables.publish("DashTest/Scheduler", self.scheduler)
        self._was_out = False

    def alerts(self) -> list[tuple[str, str, Alert]]:
        """Every alert this publishes, as ``(group, name, alert)``, for the pretend SystemCore."""
        return [
            ("Alerts", "dashtest_battery", self.test_warning),
            ("Alerts", "dashtest_on", self.test_info),
            ("Alerts", "dashtest_fault", self.test_error),
            ("CTRE", CTRE_FAULT, self.ctre_fault),
        ]

    def periodic(self, now_s: float) -> None:
        """Update every moving topic for time ``now_s`` (seconds)."""
        angle = now_s * ORBIT_RATE_RAD_PER_S
        self.orbit.set(self._orbit_pose(angle))
        bob_m = 0.5 + 0.25 * math.sin(now_s * 2.0)
        p = self._orbit_pose(angle)
        self.orbit3d.set(
            Pose3d(
                Translation3d(p.x, p.y, bob_m),
                Rotation3d(0.0, 0.0, p.rotation().radians()),
            )
        )
        self.tumble.set(
            Pose3d(
                Translation3d(p.x, p.y, bob_m),
                Rotation3d(
                    math.radians(15.0) * math.sin(now_s * 1.3),
                    math.radians(20.0) * math.sin(now_s),
                    p.rotation().radians(),
                ),
            )
        )
        volts = self._battery_volts(now_s)
        self.battery.set(volts)
        self.ctre_fault.set(volts < SAG_ALERT_V)
        commanded = self._scripted_speeds(now_s)
        self.commanded_speeds.set(ChassisVelocities(*commanded))
        late = self._scripted_speeds(now_s - SPEEDS_LAG_S)
        self.measured_speeds.set(
            ChassisVelocities(late[0] * SPEEDS_REACHED, late[1] * SPEEDS_REACHED, late[2] * SPIN_REACHED)
        )
        self.orbit_heading.set(p.rotation())
        self.gyro_value.set(-p.rotation().degrees())
        self.fleet_poses = [self._orbit_pose(angle + i * 2 * math.pi / 3) for i in range(3)]
        self.fleet.set(self.fleet_poses)
        self._follow_path(angle)
        self.seen_tags.set(self._seen_tags(p))
        self.seen_fuel.set(self._seen_fuel(p))
        self._log_target()
        into = now_s % INTAKE_CYCLE_S
        out = into < INTAKE_OUT_S
        self.intake_deployed.set(out)
        self.intake_extension.set(INTAKE_REACH_IN * math.sin(math.pi * into / INTAKE_OUT_S) if out else 0.0)
        self.modules.set([SwerveModuleVelocity(2.0, Rotation2d(angle + i * math.pi / 2)) for i in range(4)])

        step = int(now_s) % len(CYCLE)
        self.cycling.set(pack_mode(CYCLE[step], CYCLE_HEALTH[step], now_s))
        self.mode_name.set(MODE_NAMES.get(CYCLE[step], f"unnamed ({CYCLE[step]})"))

        self.blink.set(int(now_s) % 2 == 0)
        self.seconds.set(int(now_s))
        self.sine.set(math.sin(now_s))

        self._log_selected_changes()
        self.elastic.periodic(now_s)
        self._echo_toggle()
        self._echo_setpoint()
        self._log_choices()
        self._take_manual_choice()
        self._step_intake(now_s)
        self.camera_view.set(CAMERA_VIEWS[int(now_s / CAMERA_VIEW_S) % len(CAMERA_VIEWS)])
        self._log_arm_level()
        self.test_error.set(now_s % ALERT_CYCLE_S < ALERT_ON_S)
        self.elevator.set_length(0.8 + 0.4 * math.sin(now_s * 0.7))
        self.arm.set_angle(60.0 * math.sin(now_s * 1.1))
        telemetry.log("DashTest/Lift", self.lift)
        self.co_driver.seconds = now_s
        self._log_wpilib_objects(p, out)
        self._log_with_units(now_s)

    def _log_with_units(self, now_s: float) -> None:
        """Log numbers with their units, as ``telemetry.log_unit`` does for robot code in 2027."""
        telemetry.log_unit("DashTest/LiftHeight", self.elevator.get_length(), "m")
        telemetry.log_unit("DashTest/ArmAngle", self.arm.get_angle(), "deg")
        slow, fast = SHOOTER_RPM
        spin = 0.5 - 0.5 * math.cos(2 * math.pi * now_s / SHOOTER_CYCLE_S)
        telemetry.log_unit("DashTest/ShooterSpeed", slow + (fast - slow) * spin, "rpm")

    def _log_wpilib_objects(self, robot: Pose2d, intake_out: bool) -> None:
        """Move and log the Field2d, PIDController, Xbox controller and subsystem, and run its command."""
        self.field.set_robot_pose(robot)
        self.field.get_object("Fleet").set_poses(self.fleet_poses)
        telemetry.log("DashTest/Field", self.field)

        # A pretend elevator: the PID's output is its speed (m/s) toward the Lift's height,
        # for one 20 ms loop.
        speed = self.lift_pid.calculate(self.lift_height, self.elevator.get_length())
        self.lift_height = _move(self.lift_height, speed, *LIFT_LIMITS_M)
        telemetry.log("DashTest/LiftPID", self.lift_pid)

        # A pretend turret, the same way, to the goal a dashboard set.
        speed = self.turret_pid.calculate(self.turret_angle)
        self.turret_angle = _move(self.turret_angle, speed, -TURRET_LIMIT_RAD, TURRET_LIMIT_RAD)
        telemetry.log("DashTest/TurretPID", self.turret_pid)

        telemetry.log("DashTest/Driver", self.driver)
        telemetry.log("DashTest/CoDriver", self.co_driver)

        if intake_out and not self._was_out:
            self.scheduler.schedule(self.intake_run)
        self._was_out = intake_out
        telemetry.log("DashTest/Intake", self.intake)

    @staticmethod
    def _with_unit(topic: ntcore.DoubleTopic, unit: str) -> ntcore.DoublePublisher:
        """A publisher for ``topic``, with the topic's ``unit`` property set as ``telemetry.log_unit`` sets it.

        The property is set after publishing: set before, it's dropped.
        """
        publisher = topic.publish()
        topic.set_property("unit", unit)
        return publisher

    @staticmethod
    def _chooser(key: str, default: str, others: tuple[str, ...]) -> tunables.Selectable[str]:
        """A dashboard dropdown: ``default`` first, then ``others``."""
        chooser: tunables.Selectable[str] = tunables.Selectable()
        chooser.add_default(default, default)
        for name in others:
            chooser.add(name, name)
        tunables.publish(key, chooser)
        return chooser

    @staticmethod
    def _battery_volts(t: float) -> float:
        """The scripted battery at time ``t`` (s): 12.6 V resting, draining
        0.1 V a minute (full again every 10 minutes), sagging 1.4 V under a
        2 s load every 8 s."""
        resting = 12.6 - 0.1 * ((t % 600.0) / 60.0)
        load = 1.4 if t % 8.0 < 2.0 else 0.0
        return resting - load

    @staticmethod
    def _scripted_speeds(t: float) -> tuple[float, float, float]:
        """The scripted drive at time ``t`` (s): forward/back up to 2 m/s,
        strafing up to 1 m/s and spinning up to 1.5 rad/s, each on its own
        slow wave so the arrow wanders round."""
        return (2.0 * math.sin(0.4 * t), 1.0 * math.sin(0.25 * t), 1.5 * math.sin(0.3 * t))

    @staticmethod
    def _load_tags(path: Path = TAG_LAYOUT) -> list[tuple[int, float, float, float]]:
        """The AprilTags in the WPILib field file at ``path``.

        RobotPy 2027 has no AprilTag field layouts, so the tags are read from
        the field's JSON instead (WPILib's ``fields`` format).

        Args:
            path: a WPILib field JSON with a ``field-tags`` list.

        Returns:
            Each tag as (id, x meters, y meters, yaw radians), in WPILib
            2027's field frame; the yaw is the way the tag faces,
            counterclockwise from +X.

        >>> tags = DashboardTestTopics._load_tags()
        >>> len(tags)
        32
        """
        tags = []
        for tag in json.loads(path.read_text())["field-tags"]:
            where = tag["pose"]["translation"]
            q = tag["pose"]["rotation"]["quaternion"]
            w, x, y, z = q["W"], q["X"], q["Y"], q["Z"]
            yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            tags.append((tag["ID"], where["x"], where["y"], yaw))
        return tags

    def _log_target(self) -> None:
        """Log the dashboard's target when it's set, moved or cleared."""
        target = self.target_sub.get() if self.target_set_sub.get() else None
        key = None if target is None else (round(target.x, 2), round(target.y, 2), round(target.rotation().degrees()))
        if key != self._last_target:
            if key is None:
                logging.info("DashTest target cleared")
            else:
                logging.info("DashTest target: x %.2f m, y %.2f m, facing %d deg", *key)
            self._last_target = key

    def _seen_fuel(self, robot: Pose2d) -> list[Translation2d]:
        """The balls in view ahead of ``robot``, relative to it."""
        heading = robot.rotation().radians()
        seen = []
        for ball in self.fuel_spots:
            dx, dy = ball.x - robot.x, ball.y - robot.y
            # Into the robot's frame: +X its front, +Y its left.
            fwd = dx * math.cos(heading) + dy * math.sin(heading)
            left = -dx * math.sin(heading) + dy * math.cos(heading)
            if math.hypot(fwd, left) <= FUEL_VIEW_M and abs(math.atan2(left, fwd)) <= math.radians(FUEL_VIEW_DEG):
                seen.append(Translation2d(fwd, left))
        return seen

    def _seen_tags(self, robot: Pose2d) -> list[int]:
        """The tag IDs any camera would see from ``robot``, in ID order."""
        seen = set()
        heading = robot.rotation().radians()
        for _name, x_in, y_in, yaw_deg, fov_deg in CAMERAS:
            fx, fy = x_in * 0.0254, y_in * 0.0254
            cx = robot.x + fx * math.cos(heading) - fy * math.sin(heading)
            cy = robot.y + fx * math.sin(heading) + fy * math.cos(heading)
            facing = heading + math.radians(yaw_deg)
            for tag_id, tx, ty, tyaw in self.tags:
                dx, dy = tx - cx, ty - cy
                if math.hypot(dx, dy) > TAG_RANGE_M:
                    continue
                off = math.atan2(dy, dx) - facing
                off = math.atan2(math.sin(off), math.cos(off))
                if abs(off) > math.radians(fov_deg / 2):
                    continue
                # The tag faces the camera: its normal points back along the view.
                back = math.atan2(-dy, -dx) - tyaw
                back = math.atan2(math.sin(back), math.cos(back))
                if abs(back) > math.radians(TAG_FACING_DEG):
                    continue
                seen.add(tag_id)
        return sorted(seen)

    @staticmethod
    def _orbit_pose(angle: float) -> Pose2d:
        """A pose on the circle round the field center, facing along the path."""
        return Pose2d(
            CENTER.x + ORBIT_RADIUS_M * math.cos(angle),
            CENTER.y + ORBIT_RADIUS_M * math.sin(angle),
            Rotation2d(angle + math.pi / 2),
        )

    def _follow_path(self, angle: float) -> None:
        """Publish what following half the orbit at a time looks like, ``angle`` radians round it."""
        half = math.floor(angle / math.pi)
        if half != self._path_half:
            self._path_half = half
            self.active_path.set(self._half_path(half))
        self.path_target.set(self._orbit_pose(angle))
        self.path_robot.set(self._strayed(angle))

    @staticmethod
    def _half_path(half: int) -> list[Pose2d]:
        """The poses along the orbit's half number ``half``, counting from 0."""
        steps = PATH_POINTS // 2
        return [DashboardTestTopics._orbit_pose((half + i / steps) * math.pi) for i in range(steps + 1)]

    @staticmethod
    def _strayed(angle: float) -> Pose2d:
        """Where a robot that should be at ``angle`` round the orbit is: up to PATH_ERROR_M in or out."""
        should = DashboardTestTopics._orbit_pose(angle)
        out = 1.0 + PATH_ERROR_M * math.sin(angle * 2.3) / ORBIT_RADIUS_M
        return Pose2d(should.x * out, should.y * out, should.rotation())

    def _echo_toggle(self) -> None:
        on = self.toggle_sub.get()
        self.toggle_echo.set(on)
        if self._last_toggle is not None and on != self._last_toggle:
            logging.info("DashTest Toggle is now %s", on)
        self._last_toggle = on

    def _echo_setpoint(self) -> None:
        value = self.setpoint_sub.get()
        self.setpoint_echo.set(value)
        if self._last_setpoint is not None and value != self._last_setpoint:
            logging.info("DashTest Setpoint is now %s", value)
        self._last_setpoint = value

    def _take_manual_choice(self) -> None:
        """Use the dashboard's pick if it's one of the options, as
        SendableChooser does, and publish it as the active choice."""
        picked = self.manual_selected.get()
        if picked in MANUAL_OPTIONS and picked != self.manual_choice:
            logging.info("DashTest ManualChooser is now %s", picked)
            self.manual_choice = picked
        self.manual_active.set(self.manual_choice)

    def _step_intake(self, now_s: float) -> None:
        """Log changes to IntakeMode, and step it to the next mode every
        INTAKE_STEP_S seconds, from whatever it is now."""
        mode = self.intake_sub.get()
        if mode != self._intake_last:
            logging.info("DashTest IntakeMode is now %s", mode)
            self._intake_last = mode
        if self._intake_next_step_s is None:
            self._intake_next_step_s = now_s + INTAKE_STEP_S
        if now_s >= self._intake_next_step_s:
            i = INTAKE_MODES.index(mode) if mode in INTAKE_MODES else -1
            self.intake_pub.set(INTAKE_MODES[(i + 1) % len(INTAKE_MODES)])
            self._intake_next_step_s = now_s + INTAKE_STEP_S

    def _log_arm_level(self) -> None:
        level = self.arm_sub.get()
        if level != self._arm_last:
            logging.info("DashTest ArmLevel is now %s", level)
            self._arm_last = level

    def _log_choices(self) -> None:
        choices = (self.auto_chooser.get_selected(), self.test_chooser.get_selected())
        if self._last_choices is not None and choices != self._last_choices:
            logging.info("DashTest choosers now auto=%s test=%s", *choices)
        self._last_choices = choices

    def _log_selected_changes(self) -> None:
        data = bytes(self.selected_sub.get())
        if len(data) < 10 or data == self._last_selected:
            return
        if self._last_selected is not None:
            mode, health, _ = unpack_mode(data)
            logging.info("DashTest SelectedMode is now %s", MODE_NAMES.get(mode, mode))
        self._last_selected = data
