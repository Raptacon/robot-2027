"""The standard robot tests, plus checks of the scripted values."""

import math

from wpilib.testing.robot_tests import *  # noqa: F401,F403

from dashboard_test_topics import CENTER, ORBIT_RADIUS_M, DashboardTestTopics, pack_mode, unpack_mode


def test_mode_round_trips():
    assert unpack_mode(pack_mode(2, -1, 1.5)) == (2, -1, 1.5)


def test_orbit_stays_on_its_circle():
    for angle in (0.0, 1.0, 2.5):
        pose = DashboardTestTopics._orbit_pose(angle)
        assert math.isclose(math.hypot(pose.x - CENTER.x, pose.y - CENTER.y), ORBIT_RADIUS_M)


def test_battery_sags_under_load():
    assert DashboardTestTopics._battery_volts(1.0) < DashboardTestTopics._battery_volts(5.0)


# Tests written by Claude.


def test_the_field_file_has_every_tag_in_the_centered_frame():
    tags = {tag_id: (x, y, yaw) for tag_id, x, y, yaw in DashboardTestTopics._load_tags()}
    assert sorted(tags) == list(range(1, 33))
    # Tag 1 is on the red half (negative x in WPILib 2027's frame), near the field's right side.
    x, y, _yaw = tags[1]
    assert math.isclose(x, -3.607, abs_tol=0.01)
    assert math.isclose(y, -3.390, abs_tol=0.01)
    # Every tag is on the field: within half its length and width of the center.
    assert all(abs(x) < 8.4 and abs(y) < 4.1 for x, y, _ in tags.values())


def test_the_cameras_see_tags_somewhere_on_the_orbit():
    topics = object.__new__(DashboardTestTopics)  # only the tags are needed, not the publishers
    topics.tags = DashboardTestTopics._load_tags()
    seen = set()
    for step in range(72):
        seen.update(topics._seen_tags(DashboardTestTopics._orbit_pose(step * math.tau / 72)))
    assert len(seen) >= 4


def test_the_orbit_goes_round_the_field_center():
    assert (CENTER.x, CENTER.y) == (0.0, 0.0)


def test_the_pretend_systemcore_copies_alerts_in_its_format():
    import ntcore
    from wpiutil import Alert

    from fake_systemcore_alerts import FakeSystemCoreAlerts

    inst = ntcore.NetworkTableInstance.create()
    try:
        fault = Alert("Alerts", "claude_test_fault", "Pretend fault", Alert.Level.HIGH)
        note = Alert("CTRE", "claude_test_note", "Pretend note", Alert.Level.LOW)
        fake = FakeSystemCoreAlerts(inst, [("Alerts", "claude_test_fault", fault), ("CTRE", "claude_test_note", note)])
        active = inst.get_integer_topic("/Netcomm/Alerts/Alerts/0/claude_test_fault/active").subscribe(-1)
        text = inst.get_string_topic("/Netcomm/Alerts/Alerts/0/claude_test_fault/text").subscribe("")
        note_active = inst.get_integer_topic("/Netcomm/Alerts/CTRE/2/claude_test_note/active").subscribe(-1)

        fake.periodic()
        assert (active.get(), text.get(), note_active.get()) == (0, "Pretend fault", 0)

        fault.set(True)
        fake.periodic()
        came_on = active.get()
        assert came_on > 0
        fake.periodic()
        assert active.get() == came_on, "the time it came on, not the time now"

        fault.set(False)
        fake.periodic()
        assert active.get() == 0
        fault.close()
        note.close()
    finally:
        ntcore.NetworkTableInstance.destroy(inst)


def test_some_values_carry_their_unit():
    import ntcore

    inst = ntcore.NetworkTableInstance.create()
    try:
        topics = DashboardTestTopics(inst)
        battery = inst.get_topic("/DashTest/BatteryVoltage")
        assert battery.get_property("unit") == "V"
        assert [group for group, _, _ in topics.alerts()] == ["Alerts", "Alerts", "Alerts", "CTRE"]
    finally:
        ntcore.NetworkTableInstance.destroy(inst)


def test_telemetry_values_carry_their_unit():
    """telemetry.log_unit gives each topic its unit property, as dashboards read it."""
    import ntcore
    import telemetry
    from telemetry.mock_backend import SetPropertyValue

    mock = telemetry.MockTelemetryBackend()
    telemetry.TelemetryRegistry.register_backend("/", mock)
    inst = ntcore.NetworkTableInstance.create()
    try:
        DashboardTestTopics(inst).periodic(1.5)
        # WPILib gives a ProfiledPIDController's goal an empty unit ('""'), so those are left out.
        units = {
            action.path: action.value.value
            for action in mock.get_actions()
            if isinstance(action.value, SetPropertyValue) and action.value.key == "unit" and action.value.value != '""'
        }
        assert units == {
            "/DashTest/LiftHeight": '"m"',
            "/DashTest/ArmAngle": '"deg"',
            "/DashTest/ShooterSpeed": '"rpm"',
        }
        assert 2000.0 <= mock.get_last_action("/DashTest/ShooterSpeed").value <= 4000.0
        assert 0.4 <= mock.get_last_action("/DashTest/LiftHeight").value <= 1.2
    finally:
        telemetry.TelemetryRegistry.reset()
        ntcore.NetworkTableInstance.destroy(inst)


def test_a_dashboard_cancels_and_starts_commands():
    """Writes under /Tunables/ reach the commands and the scheduler, as a dashboard's clicks do."""
    import commands2
    import ntcore
    import tunables
    import wpilib

    inst = ntcore.NetworkTableInstance.create()
    root = "/Tunables/DashTest/"
    tunables.TunableRegistry.register_backend("/", wpilib.NetworkTablesTunableBackend(inst, "/Tunables"))
    scheduler = commands2.CommandScheduler.get_instance()
    # The scheduler is shared: earlier tests' commands, of the same names, may still be on it.
    scheduler.cancel_all()
    scheduler.unregister_all_subsystems()

    def loop():
        inst.flush_local()
        tunables.TunableRegistry.update()
        scheduler.run()
        tunables.TunableRegistry.update()
        inst.flush_local()

    try:
        topics = DashboardTestTopics(inst)
        running = inst.get_boolean_topic(root + "IntakeRun/running").get_entry(False)
        names = inst.get_string_array_topic(root + "Scheduler/Names").subscribe([])
        ids = inst.get_integer_array_topic(root + "Scheduler/Ids").subscribe([])
        cancel = inst.get_integer_array_topic(root + "Scheduler/Cancel").publish()
        loop()
        assert topics.intake_idle.is_scheduled()

        running.set(True)
        loop()
        assert topics.intake_run.is_scheduled()

        running.set(False)
        loop()
        loop()
        assert not topics.intake_run.is_scheduled()
        assert topics.intake_idle.is_scheduled(), "back to the default command"

        scheduler.schedule(topics.intake_run)
        loop()
        assert names.get() == ["IntakeRun"]
        cancel.set([ids.get()[names.get().index("IntakeRun")]])
        loop()
        loop()
        assert not topics.intake_run.is_scheduled()
        assert topics.intake_idle.is_scheduled(), "back to the default command"
    finally:
        tunables.TunableRegistry.reset()
        scheduler.cancel_all()
        scheduler.unregister_all_subsystems()
        ntcore.NetworkTableInstance.destroy(inst)


def test_a_dashboard_changes_gains_and_the_turrets_goal():
    """Writes under /Tunables/ reach the PID controllers, and no gain sends them past their limits."""
    import ntcore
    import tunables
    import wpilib

    inst = ntcore.NetworkTableInstance.create()
    root = "/Tunables/DashTest/"
    tunables.TunableRegistry.register_backend("/", wpilib.NetworkTablesTunableBackend(inst, "/Tunables"))
    seconds = 0.0

    def loops(topics, count):
        nonlocal seconds
        for _ in range(count):
            inst.flush_local()
            tunables.TunableRegistry.update()
            topics.periodic(seconds)
            seconds += 0.02

    try:
        topics = DashboardTestTopics(inst)
        loops(topics, 1)
        lift_p = inst.get_double_topic(root + "LiftPID/p").publish()
        goal = inst.get_double_topic(root + "TurretPID/goal").publish()
        lift_p.set(7.5)
        goal.set(1.5)
        loops(topics, 200)
        assert topics.lift_pid.get_p() == 7.5
        assert abs(topics.turret_angle - 1.5) < 0.05

        lift_p.set(1e6)
        loops(topics, 50)
        assert 0.0 <= topics.lift_height <= 2.0
    finally:
        tunables.TunableRegistry.reset()
        ntcore.NetworkTableInstance.destroy(inst)


def test_the_pretend_controller_logs_what_a_real_one_does():
    """The same .type, names and kinds of values as WPILib's DualSenseController, one button held at a time."""
    import telemetry
    import wpilib

    from pretend_controller import BUTTONS, PRESS_S, PretendController

    mock = telemetry.MockTelemetryBackend()
    telemetry.TelemetryRegistry.register_backend("/", mock)

    def logged(name, controller):
        mock.clear()
        telemetry.log(name, controller)
        return {a.path.removeprefix(f"/{name}/"): a.value for a in mock.get_actions() if not a.path.endswith("/.type")}

    try:
        real = logged("Real", wpilib.DualSenseController(0))
        assert {"LeftX", "Cross"} <= real.keys()
        pretend = PretendController()
        for i, button in enumerate(BUTTONS):
            pretend.seconds = (i + 0.5) * PRESS_S
            values = logged("Pretend", pretend)
            assert values.keys() == real.keys()
            assert {k: type(v) for k, v in values.items()} == {k: type(v) for k, v in real.items()}
            assert [k for k, v in values.items() if v is True] == [button]
        assert telemetry.get_table("Pretend").get_type() == telemetry.get_table("Real").get_type() == "HID:DualSense"
    finally:
        telemetry.TelemetryRegistry.reset()
