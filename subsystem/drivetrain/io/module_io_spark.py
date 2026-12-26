"""
The real module IO: two SPARK MAX controllers with NEO motors.

This is the only drivetrain file that talks to REV's library. Everything
else uses :class:`~subsystem.drivetrain.io.module_io.ModuleIO`, so the
module and drivetrain code is the same on the robot and in the simulator.

What happens at boot:
    Each controller is reset to its factory defaults and then sent every
    setting we use (brake mode, current limit, 12 V compensation, encoder
    units, PID gains, how often to report), without writing to its flash.
    That way a controller swapped in at an event, or one someone changed
    in the REV Hardware Client, behaves exactly like the old one.

Units:
    The encoders are set up to count in our units, so the rest of the code
    never sees motor rotations or RPM:

    - drive position in meters and speed in m/s (gear ratio and wheel size
      from the robot config);
    - steer angle in radians and speed in rad/s.

    The steer controller's angle loop wraps at +/- pi, so asking for 179
    degrees from -179 degrees turns 2 degrees, not 358.

Example:
    In ``robot.py`` on the real robot (needs CAN hardware, so not run here):

    .. code-block:: python

        from subsystem.drivetrain.io.module_io_spark import ModuleIOSpark

        front_left = ModuleIOSpark(CONFIG, CONFIG.corners[0])
"""

import logging
import math

import rev
import wpilib

from config.robot_config import CornerConfig, RobotConfig
from subsystem.drivetrain.io.module_io import ModuleInputs, ModuleIO
from utils.alerts import error_alert

log = logging.getLogger(__name__)

CAN_BUS = wpilib.CANPort.CAN_D0
"""The SystemCore CAN bus the drivetrain's SPARK MAXes are on."""

_RARELY_MS = 500
"""Report period (ms) for values we don't use, to save CAN bandwidth."""


def make_spark_max(can_id: int) -> rev.SparkMax:
    """Create a SPARK MAX for a brushless NEO on the default CAN bus.

    SystemCore has several CAN buses, so the bus number is the first argument.

    Args:
        can_id: The controller's CAN ID.
    """
    return rev.SparkMax(CAN_BUS, can_id, rev.SparkLowLevel.MotorType.BRUSHLESS)


class ModuleIOSpark(ModuleIO):
    """A :class:`~subsystem.drivetrain.io.module_io.ModuleIO` for SPARK MAX + NEO drive and steer.

    Args:
        config: The robot config (gearing, wheel size, SPARK settings).
        corner: This module's corner (CAN IDs and drive inversion).

    Attributes:
        drive: The drive SPARK MAX.
        steer: The steer SPARK MAX.
        configured: ``True`` if both controllers accepted their settings at boot.
    """

    def __init__(self, config: RobotConfig, corner: CornerConfig) -> None:
        # REV 2027 reports motor rotations and RPM; these turn them into meters and radians.
        self._m_per_rot = config.drive_m_per_motor_rot
        self._rad_per_rot = config.preset.steer_rad_per_motor_rot
        self.drive = make_spark_max(corner.drive_can_id)
        self.steer = make_spark_max(corner.steer_can_id)
        self._drive_encoder = self.drive.get_encoder()
        self._steer_encoder = self.steer.get_encoder()
        self._drive_loop = self.drive.get_closed_loop_controller()
        self._steer_loop = self.steer.get_closed_loop_controller()

        ok_drive = self._apply(self.drive, drive_config(config, corner), f"{corner.name} drive")
        ok_steer = self._apply(self.steer, steer_config(config), f"{corner.name} steer")
        self.configured = ok_drive and ok_steer
        self._config_alert = error_alert(f"Swerve {corner.name}: a SPARK MAX rejected its settings, check CAN")
        self._config_alert.set(not self.configured)

    @staticmethod
    def _apply(spark: rev.SparkMax, cfg: rev.SparkMaxConfig, what: str) -> bool:
        error = spark.configure(cfg, rev.ResetMode.RESET_SAFE_PARAMETERS, rev.PersistMode.NO_PERSIST_PARAMETERS)
        if error != rev.REVLibError.OK:
            log.error("%s SPARK MAX configure failed: %s", what, error)
            return False
        return True

    # -- ModuleIO --------------------------------------------------------------

    def update_inputs(self, inputs: ModuleInputs) -> None:
        position, position_ok = _read(self._drive_encoder.get_position())
        inputs.drive_position_m = position * self._m_per_rot
        rpm, _ = _read(self._drive_encoder.get_velocity())
        inputs.drive_velocity_mps = rpm / 60.0 * self._m_per_rot
        inputs.drive_applied_volts = _volts(self.drive)
        inputs.drive_current_amps, _ = _read(self.drive.get_output_current())
        inputs.drive_temp_c, _ = _read(self.drive.get_motor_temperature())
        inputs.drive_connected = position_ok and self.drive.get_last_error() == rev.REVLibError.OK

        angle, angle_ok = _read(self._steer_encoder.get_position())
        inputs.steer_angle_rad = math.remainder(angle * self._rad_per_rot, math.tau)
        steer_rpm, _ = _read(self._steer_encoder.get_velocity())
        inputs.steer_velocity_rad_per_s = steer_rpm / 60.0 * self._rad_per_rot
        inputs.steer_applied_volts = _volts(self.steer)
        inputs.steer_current_amps, _ = _read(self.steer.get_output_current())
        inputs.steer_temp_c, _ = _read(self.steer.get_motor_temperature())
        inputs.steer_connected = angle_ok and self.steer.get_last_error() == rev.REVLibError.OK

    def set_drive_velocity(self, velocity_mps: float, feedforward_volts: float = 0.0) -> None:
        self._drive_loop.set_setpoint(
            velocity_mps / self._m_per_rot * 60.0,
            rev.SparkBase.ControlType.VELOCITY,
            rev.ClosedLoopSlot.SLOT0,
            feedforward_volts,
            rev.SparkClosedLoopController.ArbFFUnits.VOLTAGE,
        )

    def set_drive_voltage(self, volts: float) -> None:
        self.drive.set_voltage(volts)

    def set_steer_angle(self, angle_rad: float) -> None:
        self._steer_loop.set_setpoint(angle_rad / self._rad_per_rot, rev.SparkBase.ControlType.POSITION)

    def set_steer_voltage(self, volts: float) -> None:
        self.steer.set_voltage(volts)

    def set_steer_coast(self, coast: bool) -> None:
        cfg = rev.SparkMaxConfig()
        cfg.set_idle_mode(rev.SparkBaseConfig.IdleMode.COAST if coast else rev.SparkBaseConfig.IdleMode.BRAKE)
        # Only this setting changes. Not waiting for the answer keeps the loop
        # on time, as this also runs just as the robot is enabled.
        self.steer.configure_async(cfg, rev.ResetMode.NO_RESET_SAFE_PARAMETERS, rev.PersistMode.NO_PERSIST_PARAMETERS)

    def reset_steer_angle(self, angle_rad: float) -> None:
        self._steer_encoder.set_position(angle_rad / self._rad_per_rot)


def _read(value) -> tuple[float, bool]:
    """Read a REV value as ``(number, is_fresh)`` from a 2027 REV ``Signal``.

    A ``Signal`` also says whether the value arrived recently.
    """
    if hasattr(value, "get"):
        return float(value.get()), bool(value.is_valid())
    return float(value), True


def _volts(spark: rev.SparkMax) -> float:
    """The voltage a controller is applying: output fraction times battery voltage."""
    output, _ = _read(spark.get_applied_output())
    battery, _ = _read(spark.get_bus_voltage())
    return output * battery


def drive_config(config: RobotConfig, corner: CornerConfig) -> rev.SparkMaxConfig:
    """Build the drive SPARK MAX settings for one corner.

    Args:
        config: The robot config.
        corner: The corner (for its drive inversion).

    Returns:
        A ``SparkMaxConfig`` ready for ``SparkMax.configure``.
    """
    settings = config.spark
    m_per_rot = config.drive_m_per_motor_rot
    cfg = rev.SparkMaxConfig()
    cfg.set_idle_mode(rev.SparkBaseConfig.IdleMode.BRAKE)
    cfg.inverted(corner.drive_inverted)
    cfg.smart_current_limit(settings.drive_current_limit_amps)
    cfg.voltage_compensation(12.0)
    # Meters and m/s instead of rotations and RPM. The default velocity filter
    # (32 ms x 8 samples) reports speed about 112 ms late, which spoils SysId
    # data and the speed loop. 10 ms x 2 samples (what 6328 uses) is about 5 ms.
    # REV 2027 has no encoder conversion factor: the SPARK MAX works in motor
    # rotations and RPM, and the code converts at the edge (see ModuleIOSpark).
    # Its P gain acts on RPM error, so scale ours (volts per m/s) to match.
    # TODO: the NEO's velocity-filter settings (10 ms x 2 samples on 2026) have no
    # 2027 setting yet; check the speed lag on the bench.
    cfg.closed_loop.pid(settings.drive_kp * m_per_rot / 60.0, 0.0, 0.0)
    _set_report_periods(cfg, settings.encoder_period_ms)
    return cfg


def steer_config(config: RobotConfig) -> rev.SparkMaxConfig:
    """Build the steer SPARK MAX settings (the same for every corner).

    Args:
        config: The robot config.

    Returns:
        A ``SparkMaxConfig`` ready for ``SparkMax.configure``.
    """
    settings = config.spark
    rad_per_rot = config.preset.steer_rad_per_motor_rot
    cfg = rev.SparkMaxConfig()
    cfg.set_idle_mode(rev.SparkBaseConfig.IdleMode.BRAKE)
    cfg.inverted(config.preset.steer_inverted)
    cfg.smart_current_limit(settings.steer_current_limit_amps)
    cfg.voltage_compensation(12.0)
    # The SPARK MAX works in motor rotations, so scale the gains (per radian) to match.
    cfg.closed_loop.pid(settings.steer_kp * rad_per_rot, 0.0, settings.steer_kd * rad_per_rot)
    cfg.closed_loop.position_wrapping_enabled(True).position_wrapping_input_range(
        -0.5 / rad_per_rot * math.tau, 0.5 / rad_per_rot * math.tau
    )
    _set_report_periods(cfg, settings.encoder_period_ms)
    return cfg


def _set_report_periods(cfg: rev.SparkMaxConfig, encoder_period_ms: int) -> None:
    """Report the encoder every loop and slow down the values we never read."""
    signals = cfg.signals
    signals.primary_encoder_position_period_ms(encoder_period_ms)
    signals.primary_encoder_velocity_period_ms(encoder_period_ms)
    signals.applied_output_period_ms(encoder_period_ms)
    signals.output_current_period_ms(encoder_period_ms)
    # Applied volts = applied output x bus voltage, so SysId needs both fresh.
    signals.bus_voltage_period_ms(encoder_period_ms)
    signals.analog_position_period_ms(_RARELY_MS)
    signals.analog_velocity_period_ms(_RARELY_MS)
    signals.analog_voltage_period_ms(_RARELY_MS)
    signals.absolute_encoder_position_period_ms(_RARELY_MS)
    signals.absolute_encoder_velocity_period_ms(_RARELY_MS)
