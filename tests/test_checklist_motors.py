"""
Checklist steps that run motors (``Checklist.run``): when they may, when they stop, and what is kept off them.

These use WPILib's real command scheduler, Driver Station and controller simulation, with a
:class:`Mechanism` that notes the last thing it was told in place of a motor.

Tests written by Claude.
"""

import gc
import json

import commands2
import hal
import ntcore
import pytest
import wpilib
from commands2.button import Trigger
from wpilib.simulation import DriverStationSim, GamepadSim

from raptaboard_robot import Checklist, ChecklistError, controller_button, seen, within
from raptaboard_robot.checkout import Checkout
from raptaboard_robot.run import Run

HOLD = "Hold A on controller 0 to start"
KEEP = "Keep holding A on controller 0"
CLEAR = "Check that everyone is clear of the robot"
ENABLE = "Click Enable in the Driver Station"
UTILITY = "Pick Utility mode in the Driver Station"


class Mechanism(commands2.Subsystem):
    """Holds what its motor was last told, and starts with a default command."""

    def __init__(self, name):
        super().__init__()
        self.set_name(name)
        self.output = "nothing"
        self.set_default_command(self.go("default"))

    def go(self, output, name=""):
        def end(interrupted):
            self.output = "stopped"

        command = commands2.FunctionalCommand(
            lambda: None, lambda: setattr(self, "output", output), end, lambda: False, self
        )
        command.set_name(name or output)
        return command


class Robot:
    """A robot with a flywheel and a drivetrain, a checklist, and one controller."""

    def __init__(self, nt, **step):
        self.now = 0.0
        self.scheduler = commands2.CommandScheduler.get_instance()
        self.flywheel, self.drive = Mechanism("Flywheel"), Mechanism("Drive")
        self.rpm = 0.0
        # Straight from the Driver Station, as a team's own bindings are.
        self.pad = wpilib.Gamepad(0)
        self.sim = GamepadSim(self.pad)
        settings = {
            "button": controller_button(0, "face_down"),
            "limit_s": 5.0,
            "check": within(lambda: self.rpm, 2000, tolerance=50, for_s=1.0, unit="rpm"),
        } | step
        self.list = Checklist("flywheel", "Flywheel")
        self.list.run("spin", "Spin to 2000 rpm", self.flywheel.go("test"), **settings)
        self.list.confirm("look", "Nothing loose")
        self.checkout = Checkout(instance=nt, clock=lambda: self.now)
        self.checkout.add(self.list)
        self.count = 0
        self.request = nt.get_string_topic("/Checkout/Request").publish_ex(
            "json", {}, ntcore.PubSubOptions(send_all=True)
        )

    def mode(self, mode=hal.RobotMode.UTILITY, *, enabled=True, fms=False):
        DriverStationSim.set_ds_attached(True)
        DriverStationSim.set_robot_mode(mode)
        DriverStationSim.set_fms_attached(fms)
        DriverStationSim.set_enabled(enabled)
        self.loops(2)

    def loops(self, count=1):
        """What TimedCommandRobot does each loop."""
        for _ in range(count):
            self.now += 0.02
            DriverStationSim.notify_new_data()
            self.scheduler.run()
            self.checkout.periodic(enabled=wpilib.RobotState.is_enabled())

    def unplug(self):
        self.sim.set_buttons_available(0)
        self.sim.set_axes_available(0)
        self.sim.set_povs_available(0)

    def wait(self, seconds):
        self.loops(round(seconds / 0.02))

    def hold(self, on=True, button="face_down"):
        getattr(self.sim, f"set_{button}_button")(on)
        self.loops(2)

    def tap(self, action, **more):
        self.count += 1
        run = self.checkout.run
        where = {}
        if run is not None:
            where = {"run": run.number, "path": list(run.place.path), "step": run.place.step.id, "try": run.tries}
        self.request.set(json.dumps({"id": f"tap-{self.count}", "action": action} | where | more))
        self.loops(2)

    def begin(self):
        self.mode(enabled=False)
        self.tap("begin", list="flywheel", run=1)
        self.mode()

    @property
    def at(self):
        return self.checkout.run.phase, self.checkout.run.message


@pytest.fixture
def make():
    """Builds a :class:`Robot`; afterwards the scheduler and Driver Station are as new."""
    commands2.CommandScheduler.reset_instance()
    nt = ntcore.NetworkTableInstance.create()
    nt.start_local()
    DriverStationSim.reset_data()
    hal.initialize()
    wpilib.RobotState.observe_user_program_starting()  # Until then there is no mode.

    def build(plugged_in=True, **step):
        robot = Robot(nt, **step)
        robot.sim.set_face_down_button(False)
        robot.sim.set_face_right_button(False)
        robot.sim.set_buttons_available(0x7FFF)
        if not plugged_in:
            robot.unplug()
        robot.loops()
        return robot

    yield build
    commands2.CommandScheduler.get_instance().cancel_all()
    commands2.CommandScheduler.reset_instance()
    DriverStationSim.reset_data()
    DriverStationSim.notify_new_data()
    nt.stop_local()
    # Before its number is used again: an old robot thrown away later would close the next one's topics.
    gc.collect()
    ntcore.NetworkTableInstance.destroy(nt)


class TestHolding:
    def test_what_the_dashboard_gets(self, make):
        shown = make(ask="Did it settle?").list.to_dict()["steps"][0]
        assert (shown["kind"], shown["control"], shown["limit_s"]) == ("run", "hold", 5.0)
        assert shown["controller"] == {"port": 0, "button": "face_down", "label": "A"}
        assert (shown["verdict"], shown["acknowledge"]) == ("both", True)

    def test_from_holding_to_the_answer(self, make):
        robot = make(ask="Did the graph settle?")
        robot.begin()
        assert robot.at == ("ready", HOLD)
        assert robot.flywheel.output == "stopped"  # Its default command is off: the step has it.
        robot.hold()
        assert robot.at == ("running", f"{KEEP}. Waiting for 2000 rpm")
        assert robot.flywheel.output == "test"
        robot.rpm = 2010.0
        robot.wait(1.2)
        # The robot is content, and it runs on for the operator to look.
        look = f"The robot saw 2010 rpm for 1.0 s. {KEEP} and look:\nDid the graph settle?\nLet go to answer"
        assert robot.at == ("running", look)
        robot.wait(2)
        assert robot.flywheel.output == "test"
        robot.hold(False)
        assert robot.at == ("judging", "2010 rpm for 1.0 s")
        assert robot.flywheel.output == "stopped"
        robot.tap("pass")
        result = robot.checkout.run.results[0]
        assert (result["result"], result["robot"], result["operator"]) == ("pass", "pass", "pass")
        assert robot.at[0] == "waiting"
        robot.loops()
        assert robot.flywheel.output == "default"  # Given back.

    @pytest.mark.parametrize("end", ["time", "disable"])
    def test_other_ways_to_stop_looking_ask_too(self, make, end):
        robot = make(ask="Did the graph settle?", limit_s=3.0)
        robot.begin()
        robot.rpm = 2000.0
        robot.hold()
        robot.wait(1.2)
        assert robot.at[0] == "running"
        if end == "time":
            robot.wait(2)
        else:
            robot.mode(enabled=False)
        assert robot.at == ("judging", "2000 rpm for 1.0 s")
        assert robot.flywheel.output != "test"

    def test_the_robots_no_stops_it_and_nobody_is_asked(self, make):
        robot = make(ask="Did the graph settle?", limit_s=2.0)
        robot.begin()
        robot.hold()
        robot.wait(2.1)
        assert robot.at[0] == "failed"
        assert robot.flywheel.output == "stopped"

    def test_letting_go_stops_it_in_two_loops_and_the_check_starts_over(self, make):
        robot = make()
        robot.begin()
        robot.rpm = 2000.0
        robot.hold()
        robot.wait(0.8)
        robot.sim.set_face_down_button(False)
        robot.loops(2)
        assert robot.flywheel.output == "stopped"
        assert robot.at == ("ready", f"Stopped before it was done. {HOLD}")
        robot.hold()
        robot.wait(0.8)
        assert robot.at[0] == "running"
        robot.wait(0.4)
        assert robot.checkout.run.waits_for_next
        assert robot.checkout.run.results == []

    def test_the_time_limit_fails_it_and_a_new_try_needs_a_new_press(self, make):
        robot = make(limit_s=2.0)
        robot.begin()
        robot.hold()
        robot.wait(2.1)
        assert robot.at[0] == "failed"
        assert robot.flywheel.output == "stopped"
        robot.tap("retry")
        assert robot.at == ("blocked", "Let go of A on controller 0 first")
        assert robot.flywheel.output == "stopped"
        robot.hold(False)
        robot.hold()
        assert robot.at[0] == "running"

    def test_a_button_already_down_starts_nothing(self, make):
        robot = make()
        robot.sim.set_face_down_button(True)
        robot.begin()
        robot.wait(1)
        assert robot.at == ("blocked", "Let go of A on controller 0 first")
        assert robot.flywheel.output != "test"

    @pytest.mark.parametrize("action", ["fail", "end"])
    def test_an_answer_while_held_stops_it(self, make, action):
        robot = make()
        robot.begin()
        robot.hold()
        robot.tap(action)
        robot.wait(0.2)
        assert robot.flywheel.output == ("stopped" if action == "fail" else "default")

    def test_the_operator_alone_decides(self, make):
        robot = make(check=None, ask="Did it turn the right way?")
        robot.begin()
        robot.hold()
        robot.wait(1)
        assert robot.at == ("running", f"{KEEP} and look:\nDid it turn the right way?\nLet go to answer")
        robot.hold(False)
        assert robot.at[0] == "judging"
        robot.tap("fail")
        assert robot.checkout.run.results[0]["reason"] == "The operator said no"

    def test_the_operator_alone_still_has_a_time_limit(self, make):
        robot = make(check=None, ask="Did it turn the right way?", limit_s=1.0)
        robot.begin()
        robot.hold()
        robot.wait(1.2)
        assert robot.at == ("judging", "ran for 1 s")
        assert robot.flywheel.output == "stopped"

    def test_a_toggle(self, make):
        robot = make(toggle=True)
        robot.begin()
        assert robot.at == ("ready", "Press A on controller 0 to start")
        robot.hold()
        robot.hold(False)
        robot.wait(1)
        assert robot.at[0] == "running"
        assert robot.flywheel.output == "test"
        robot.hold()
        assert robot.at[0] == "ready"
        assert robot.flywheel.output == "stopped"
        robot.hold(False)
        robot.hold()
        robot.hold(False)
        robot.mode(enabled=False)
        robot.mode()
        robot.wait(1)
        assert robot.at == ("ready", "Press A on controller 0 to start")
        assert robot.flywheel.output == "stopped"

    def test_a_check_that_passes_moves_on_to_the_next_motor_step(self, make):
        """Neither goes on by itself: the second one waits for the button to be let go."""
        robot = make(check=seen(lambda: robot.rpm > 0))
        second = Mechanism("Second")
        more = Checklist("two", "Two")
        for name, mechanism in (("one", robot.flywheel), ("two", second)):
            more.run(
                name,
                name,
                mechanism.go(f"test {name}"),
                button=controller_button(0, "face_down"),
                limit_s=5,
                check=seen(lambda: robot.rpm > 0),
            )
        robot.checkout.add(more)
        robot.mode(enabled=False)
        robot.tap("begin", list="two", run=1)
        robot.mode()
        robot.hold()
        robot.rpm = 1.0
        robot.wait(1)
        assert robot.checkout.run.place.step.id == "two"
        assert robot.at == ("blocked", "Let go of A on controller 0 first")
        assert (robot.flywheel.output, second.output) == ("default", "stopped")


class TestSafety:
    @pytest.mark.parametrize(
        ("mode", "says"),
        [
            ({"enabled": False}, f"1. {CLEAR}\n2. {ENABLE}"),
            (
                {"mode": hal.RobotMode.TELEOPERATED},
                f"1. {UTILITY}\n2. {CLEAR}\n3. {ENABLE}",
            ),
            ({"fms": True}, "Motors can't be tested on the field: the FMS is connected"),
        ],
    )
    def test_when_it_may_not_run(self, make, mode, says):
        robot = make()
        robot.begin()
        robot.hold()
        assert robot.flywheel.output == "test"
        robot.mode(**mode)
        assert robot.at == ("blocked", says)
        assert robot.flywheel.output != "test"
        robot.mode()
        # Held all along, and it still doesn't start again by itself.
        assert robot.at == ("blocked", "Let go of A on controller 0 first")
        assert robot.flywheel.output != "test"

    def test_an_unplugged_controller_stops_it(self, make):
        robot = make()
        robot.begin()
        robot.hold()
        robot.unplug()
        robot.loops(2)
        assert robot.at == ("blocked", "Plug in controller 0")
        assert robot.flywheel.output == "stopped"

    def test_a_missing_controller_is_said_before_enabling(self, make):
        robot = make(plugged_in=False)
        robot.mode(enabled=False)
        robot.tap("begin", list="flywheel", run=1)
        assert robot.at == ("blocked", f"1. Plug in controller 0\n2. {CLEAR}\n3. {ENABLE}")
        robot.mode(hal.RobotMode.TELEOPERATED, enabled=False)
        everything = f"1. Plug in controller 0\n2. {UTILITY}\n3. {CLEAR}\n4. {ENABLE}"
        assert robot.at == ("blocked", everything)

    def test_it_stops_if_the_checkout_isnt_called_any_more(self, make):
        robot = make()
        robot.begin()
        robot.hold()
        assert robot.flywheel.output == "test"
        for _ in range(4):
            robot.scheduler.run()
        assert robot.flywheel.output == "stopped"


class TestOwning:
    def test_a_normal_button_for_the_same_subsystem_does_nothing(self, make):
        robot = make()
        Trigger(robot.pad.get_face_right_button).while_true(robot.flywheel.go("normal"))
        robot.begin()
        robot.hold(button="face_right")
        assert robot.flywheel.output == "stopped"
        robot.hold()
        assert robot.flywheel.output == "test"
        robot.hold(False)
        # Between two holds too.
        robot.hold(False, button="face_right")
        robot.hold(button="face_right")
        assert robot.flywheel.output == "stopped"
        robot.tap("end")
        robot.hold(False, button="face_right")
        robot.hold(button="face_right")
        assert robot.flywheel.output == "normal"

    def test_also_own(self, make):
        """Such as the drivetrain, whose default command reads the sticks."""
        drive = Mechanism("Other drive")
        robot = make(also_own=[drive])
        robot.begin()
        assert (robot.drive.output, drive.output) == ("default", "stopped")

    def test_an_idle_command_runs_between_holds(self, make):
        arm = Mechanism("Arm")
        robot = make(idle=arm.go("hold position"))
        robot.begin()
        assert arm.output == "hold position"
        robot.hold()
        assert arm.output == "stopped"
        robot.hold(False)
        assert arm.output == "hold position"

    def test_cancel_all_stops_it_until_the_button_is_let_go(self, make):
        robot = make()
        robot.begin()
        robot.hold()
        robot.scheduler.cancel_all()
        robot.loops(3)
        assert robot.at == ("blocked", "Something else stopped it. Let go of A on controller 0 first")
        assert robot.flywheel.output == "stopped"
        robot.hold(False)
        assert robot.at == ("ready", f"Something else stopped it. {HOLD}")
        robot.hold()
        assert robot.flywheel.output == "test"

    def test_a_command_that_wont_give_way(self, make):
        robot = make()
        stubborn = robot.flywheel.go("climb", "Climb").with_interrupt_behavior(
            commands2.InterruptionBehavior.CANCEL_INCOMING
        )
        Trigger(robot.pad.get_face_right_button).on_true(stubborn)
        robot.mode()
        robot.hold(button="face_right")
        assert robot.flywheel.output == "climb"
        # Begin while disabled would have ended it, so the run is put there.
        robot.checkout.run = Run(robot.list, number=1, now=robot.now)
        robot.loops(2)
        assert robot.at == ("blocked", "Climb is using the Flywheel: stop it first")

    def test_another_command_that_starts_is_pointed_out(self, make):
        """Its subsystem isn't the step's, so nothing stops it: most likely its button works in every mode."""
        robot = make()
        Trigger(robot.pad.get_face_down_button).while_true(robot.drive.go("snap", "Snap to 0"))
        robot.begin()
        robot.hold()
        robot.wait(0.1)
        assert "Also started: Snap to 0" in robot.at[1]
        robot.hold(False)
        assert "Also started: Snap to 0" in robot.at[1]  # Still there to read once the hand is free.

    def test_a_command_that_ends_by_itself_isnt_repeated(self, make):
        starts = []
        flywheel = Mechanism("Hood")
        once = commands2.InstantCommand(lambda: starts.append(1), flywheel)
        robot = make(check=None, ask="Did it move?")
        more = Checklist("once", "Once")
        button = controller_button(0, "face_down")
        more.run("go", "Go", once, button=button, limit_s=5, ask="Did it move?")
        robot.checkout.add(more)
        robot.mode(enabled=False)
        robot.tap("begin", list="once", run=1)
        robot.mode()
        robot.hold()
        robot.wait(1)
        assert starts == [1]


class TestMistakes:
    def test_in_a_step(self, make):
        robot = make()
        button = controller_button(0, "face_down")
        bad = Checklist("bad", "Bad")
        with pytest.raises(ChecklistError, match="needs a check, or an ask"):
            bad.run("a", "A", robot.flywheel.go("x"), button=button, limit_s=5)
        with pytest.raises(ChecklistError, match="has no subsystem"):
            bad.run("a", "A", commands2.InstantCommand(), button=button, limit_s=5, ask="Well?")
        with pytest.raises(ChecklistError, match="limit_s"):
            bad.run("a", "A", robot.flywheel.go("x"), button=button, limit_s=0, ask="Well?")
        with pytest.raises(ValueError, match="no button 'A'"):
            controller_button(0, "A")
        with pytest.raises(ValueError, match="numbered 0 to 5"):
            controller_button(6, "face_down")

    def test_one_command_in_two_steps(self, make):
        robot = make()
        command, button = robot.flywheel.go("x"), controller_button(0, "face_down")
        bad = Checklist("bad", "Bad")
        bad.run("a", "A", command, button=button, limit_s=5, ask="Well?")
        bad.run("b", "B", command, button=button, limit_s=5, ask="Well?")
        with pytest.raises(ChecklistError, match="step 'b': its command .* Make a new one"):
            robot.checkout.add(bad)
