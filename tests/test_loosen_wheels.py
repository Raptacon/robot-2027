"""
The Loosen wheels switch on the whole simulated robot.

Tests written by Claude. They ask REV's simulated SPARK MAXes which idle mode
they are in, so they check what really reached the motor controllers.
"""

import ntcore
import rev

SWITCH = "/Tunables/Characterization/Loosen wheels"
COAST = rev.SparkBaseConfig.IdleMode.COAST
BRAKE = rev.SparkBaseConfig.IdleMode.BRAKE


def modes(robot) -> tuple[set, set]:
    """The steer motors' idle modes, and the drive motors'."""
    ios = [module.io for module in robot.drivetrain.modules]
    return (
        {io.steer.config_accessor.get_idle_mode() for io in ios},
        {io.drive.config_accessor.get_idle_mode() for io in ios},
    )


def test_the_switch_loosens_only_the_steering_and_only_while_disabled(control, robot):
    network = ntcore.NetworkTableInstance.get_default()
    with control.run_robot():
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        switch = network.get_boolean_topic(SWITCH).get_entry(False)
        assert modes(robot) == ({BRAKE}, {BRAKE})

        switch.set(True)
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert modes(robot) == ({COAST}, {BRAKE})
        assert switch.get()

        switch.set(False)
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert modes(robot) == ({BRAKE}, {BRAKE})

        # Left on: enabling the robot turns it off, and it stays off.
        switch.set(True)
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert modes(robot)[0] == {COAST}
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        assert modes(robot)[0] == {BRAKE}
        assert not switch.get()
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert modes(robot)[0] == {BRAKE}

        # Turned on while enabled, it does nothing and goes off again.
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        switch.set(True)
        control.step_timing(seconds=0.5, autonomous=False, enabled=True)
        assert modes(robot)[0] == {BRAKE}
        assert not switch.get()


def test_the_other_steer_settings_stay(control, robot):
    network = ntcore.NetworkTableInstance.get_default()
    with control.run_robot():
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        steer = robot.drivetrain.modules[0].io.steer.config_accessor
        before = steer.closed_loop.get_p(), steer.get_smart_current_limit(), steer.get_inverted()
        network.get_boolean_topic(SWITCH).get_entry(False).set(True)
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)
        assert steer.get_idle_mode() == COAST
        assert before == (steer.closed_loop.get_p(), steer.get_smart_current_limit(), steer.get_inverted())
