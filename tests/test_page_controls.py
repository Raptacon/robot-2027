"""
A page's controls (``Page.control``): when their motors may run, when they stop, and what is kept off them.

These use WPILib's real command scheduler, Driver Station, controller simulation and
NetworkTables, with simulated time that only moves with the loops.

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
from wpilib.simulation import DriverStationSim, GamepadSim, pause_timing, resume_timing, step_timing

from raptaboard_robot import Checklist, Page, PageError, controller_button, label, seen
from raptaboard_robot.checkout import Checkout

ALL_CLEAR = "Check that everyone is clear of the robot"
ENABLE = "Click Enable in the Driver Station"
READY = "Ready: the buttons work now"


class Mechanism(commands2.Subsystem):
    """Holds what its motor was last told, and starts with a default command."""

    def __init__(self, name):
        super().__init__()
        self.set_name(name)
        self.output = "nothing"
        self.set_default_command(self.go("default"))

    def go(self, output, loops=None):
        left = [0]

        def start():
            left[0] = loops or 0

        def run():
            self.output = output
            left[0] -= 1

        def end(interrupted):
            self.output = "stopped"

        command = commands2.FunctionalCommand(start, run, end, lambda: loops is not None and left[0] <= 0, self)
        command.set_name(output)
        return command


class Robot:
    """A robot with an arm, a page that moves it up (A, held) and down (B, a toggle), and one controller."""

    def __init__(self, nt, up_loops=None, idle=False, also_drive=False):
        self.nt = nt
        self.scheduler = commands2.CommandScheduler.get_instance()
        self.arm, self.drive = Mechanism("Arm"), Mechanism("Drive")
        self.pad = wpilib.Gamepad(0)
        self.sim = GamepadSim(self.pad)
        self.page = Page("arm", "Arm")
        self.page.row(label("The arm"))
        also = [self.drive] if also_drive else []
        a, b = controller_button(0, "face_down"), controller_button(0, "face_right")
        self.page.control("Up", self.arm.go("up", up_loops), button=a, limit_s=2, also_own=also)
        self.page.control("Down", self.arm.go("down"), button=b, limit_s=5, toggle=True)
        if idle:
            self.page.idle(self.arm.go("hold still"))
        self.page.publish(nt)
        self.state = nt.get_string_topic("/Checkout/PageControls").subscribe("{}")
        self.shown = nt.get_string_topic("/Checkout/OpenPage").publish()
        self.checkout = None

    def open(self, id="arm"):
        self.shown.set(id)
        self.loops(2)

    def mode(self, mode=hal.RobotMode.UTILITY, *, enabled=True, fms=False):
        DriverStationSim.set_ds_attached(True)
        DriverStationSim.set_robot_mode(mode)
        DriverStationSim.set_fms_attached(fms)
        DriverStationSim.set_enabled(enabled)
        self.loops(2)

    def loops(self, count=1):
        for _ in range(count):
            step_timing(0.02)
            DriverStationSim.notify_new_data()
            self.scheduler.run()
            if self.checkout is not None:
                self.checkout.periodic(enabled=wpilib.RobotState.is_enabled())

    def wait(self, seconds):
        self.loops(round(seconds / 0.02))

    def plug_in(self, on=True):
        self.sim.set_buttons_available(0x7FFF if on else 0)
        self.sim.set_axes_available(0x3F if on else 0)
        self.sim.set_povs_available(1 if on else 0)
        self.loops(2)

    def a(self, on=True):
        self.sim.set_face_down_button(on)
        self.loops(2)

    def b(self, on=True):
        self.sim.set_face_right_button(on)
        self.loops(2)

    @property
    def says(self):
        state = json.loads(self.state.get())
        return state.get("phase"), state.get("message")


@pytest.fixture
def make():
    """Builds a :class:`Robot`; afterwards the scheduler, the time and the Driver Station are as new."""
    commands2.CommandScheduler.reset_instance()
    nt = ntcore.NetworkTableInstance.create()
    nt.start_local()
    DriverStationSim.reset_data()
    hal.initialize()
    wpilib.RobotState.observe_user_program_starting()
    pause_timing()
    robots = []

    def build(ready=True, **settings):
        robot = Robot(nt, **settings)
        robots.append(robot)
        robot.sim.set_face_down_button(False)
        robot.sim.set_face_right_button(False)
        robot.plug_in()
        if ready:
            robot.mode()
            robot.open()
            assert robot.says == ("ready", READY)
        return robot

    yield build
    commands2.CommandScheduler.get_instance().cancel_all()
    commands2.CommandScheduler.reset_instance()
    for robot in robots:
        robot.page.withdraw()
    robots.clear()
    resume_timing()
    DriverStationSim.reset_data()
    DriverStationSim.notify_new_data()
    nt.stop_local()
    gc.collect()
    ntcore.NetworkTableInstance.destroy(nt)


class TestRunning:
    def test_what_the_dashboard_gets(self, make):
        up, down = make().page.to_dict()["controls"]
        assert up == {
            "title": "Up",
            "control": "hold",
            "controller": {"port": 0, "button": "face_down", "label": "A"},
            "limit_s": 2.0,
        }
        assert (down["title"], down["control"]) == ("Down", "toggle")

    def test_it_runs_while_held(self, make):
        robot = make()
        assert robot.arm.output == "stopped", "its default command is off"
        robot.a()
        assert robot.arm.output == "up"
        assert robot.says == ("running", "Up. Let go of A on controller 0 to stop")
        assert json.loads(robot.state.get())["running"] == 0
        robot.a(False)
        assert robot.arm.output == "stopped"
        assert robot.says == ("ready", READY)

    def test_a_toggle(self, make):
        robot = make()
        robot.b()
        robot.b(False)
        robot.wait(1)
        assert robot.arm.output == "down"
        assert robot.says == ("running", "Down. Press B on controller 0 to stop")
        robot.b()
        assert robot.arm.output == "stopped"

    def test_one_at_a_time(self, make):
        robot = make()
        robot.a()
        robot.b()
        assert robot.arm.output == "up"
        robot.a(False)
        robot.wait(0.2)
        assert robot.arm.output == "stopped", "B was pressed while Up ran: it needs a new press"
        assert robot.says == ("blocked", "Let go of B on controller 0 first")
        robot.b(False)
        robot.b()
        assert robot.arm.output == "down"

    def test_the_time_limit(self, make):
        robot = make()
        robot.a()
        robot.wait(1.8)
        assert robot.arm.output == "up"
        robot.wait(0.3)
        assert robot.arm.output == "stopped"
        assert robot.says == ("blocked", "Stopped after 2 s. Let go of A on controller 0 first")
        robot.a(False)
        assert robot.says == ("ready", "Stopped after 2 s")
        robot.a()
        assert robot.arm.output == "up"

    def test_a_command_that_ends_by_itself(self, make):
        robot = make(up_loops=5)
        robot.a()
        robot.loops(10)
        assert robot.arm.output == "stopped"
        assert robot.says == ("blocked", "Up: done. Let go of A on controller 0 first")
        robot.a(False)
        robot.a()
        assert robot.arm.output == "up"

    def test_idle_runs_between_presses(self, make):
        robot = make(idle=True)
        assert robot.arm.output == "hold still"
        robot.a()
        assert robot.arm.output == "up"
        robot.a(False)
        assert robot.arm.output == "hold still"


class TestWhenItMayNot:
    def test_only_the_open_page(self, make):
        robot = make()
        robot.a()
        robot.open("")
        assert robot.arm.output == "default", "given back"
        assert json.loads(robot.state.get()) == {}
        robot.open()
        assert robot.arm.output == "stopped", "still held from before: a new press"
        robot.a(False)
        robot.a()
        assert robot.arm.output == "up"

    def test_it_stops_when_raptaboard_goes(self, make):
        robot = make()
        robot.a()
        robot.shown.close()
        robot.loops(3)
        assert robot.arm.output == "default"

    def test_a_page_taken_back(self, make):
        robot = make()
        robot.a()
        robot.page.withdraw()
        robot.loops(2)
        assert robot.arm.output == "default"
        robot.page.publish(robot.nt)
        robot.loops(2)
        assert robot.arm.output == "stopped"
        robot.a(False)
        robot.a()
        assert robot.arm.output == "up"

    @pytest.mark.parametrize(
        ("mode", "says"),
        [
            ({"enabled": False}, f"1. {ALL_CLEAR}\n2. {ENABLE}"),
            (
                {"mode": hal.RobotMode.TELEOPERATED},
                f"1. Pick Utility mode in the Driver Station\n2. {ALL_CLEAR}\n3. {ENABLE}",
            ),
            ({"fms": True}, "Motors can't be tested on the field: the FMS is connected"),
        ],
    )
    def test_the_wrong_mode_stops_it(self, make, mode, says):
        robot = make()
        robot.b()
        robot.b(False)
        robot.a()
        robot.mode(**mode)
        assert robot.arm.output not in ("up", "down")
        assert robot.says == ("blocked", says)
        robot.mode()
        assert robot.arm.output == "stopped", "A is still held, and the toggle is off"
        assert robot.says == ("blocked", "Let go of A on controller 0 first")

    @pytest.mark.parametrize("button", ["a", "b"])
    def test_an_unplugged_controller_stops_it(self, make, button):
        robot = make()
        press = getattr(robot, button)
        press()
        if button == "b":
            press(False)
        robot.plug_in(False)
        assert robot.arm.output == "stopped"
        assert robot.says[0] == "blocked"
        assert robot.says[1].endswith("Plug in controller 0")
        robot.plug_in()
        assert robot.arm.output == "stopped"

    def test_plugging_back_in_with_the_button_down_starts_nothing(self, make):
        robot = make()
        robot.a()
        robot.plug_in(False)
        robot.sim.set_face_down_button(True)
        robot.plug_in()
        robot.loops(5)
        assert robot.arm.output == "stopped"

    def test_cancel_all_stops_it(self, make):
        robot = make()
        robot.a()
        robot.scheduler.cancel_all()
        robot.loops(3)
        assert robot.arm.output != "up"
        assert robot.says == ("blocked", "Something else stopped it. Let go of A on controller 0 first")


class TestOtherCommands:
    def test_normal_buttons_do_nothing(self, make):
        robot = make(also_drive=True)
        Trigger(robot.pad.get_face_down_button).while_true(robot.arm.go("normal"))
        robot.drive.go("sticks").schedule()
        robot.loops(2)
        assert robot.drive.output == "stopped"
        robot.a()
        assert robot.arm.output == "up"

    def test_another_command_that_starts_is_pointed_out(self, make):
        robot = make()
        Trigger(robot.pad.get_face_down_button).while_true(robot.drive.go("normal"))
        robot.a()
        robot.loops(2)
        assert robot.says[1].endswith("Also started: normal")

    def test_a_checklists_step_comes_first(self, make):
        robot = make()
        steps = Checklist("arm", "Arm")
        step = robot.arm.go("step")
        steps.run("up", "Arm up", step, button=controller_button(0, "face_down"), limit_s=5, check=seen(lambda: False))
        robot.checkout = Checkout(instance=robot.nt)
        robot.checkout.add(steps)
        robot.mode(enabled=False)
        ask = robot.nt.get_string_topic("/Checkout/Request").publish_ex("json", {}, ntcore.PubSubOptions(send_all=True))
        ask.set(json.dumps({"id": "1", "action": "begin", "list": "arm", "run": 1}))
        robot.loops(2)
        robot.mode()
        assert robot.says == ("blocked", "The checklist's step has the motors now")
        robot.a()
        assert robot.arm.output == "step"
        robot.checkout.run.stop("enough", 0.0)
        robot.loops(6)
        assert robot.arm.output == "stopped", "the page has it back, and A is still down"
        robot.a(False)
        robot.a()
        assert robot.arm.output == "up"


class TestHints:
    def test_what_the_dashboard_gets(self):
        page = Page("intake", "Intake")
        page.hint("Run the intake", "face_right", controller="mechanisms", how="hold")
        page.hint("Drive", "left_stick_move")
        page.hint("Shoot", "right_trigger", controller=1, label="R2")
        page.hint("Lights", "face_up")
        run, drive, shoot, lights = page.to_dict()["controls"]
        assert run == {
            "title": "Run the intake",
            "hint": True,
            "control": "hold",
            "controller": {"button": "face_right", "label": "B", "name": "mechanisms"},
        }
        assert (drive["control"], drive["controller"]["port"]) == ("move", 0)
        assert (shoot["control"], shoot["controller"]["label"]) == ("hold", "R2")
        assert lights["control"] == "press"
        assert page.controls is None, "nothing here runs or owns anything"

    def test_the_robots_own_button_works_as_ever(self, make):
        """Beside a control, in any mode, and on a page that's open."""
        robot = make()
        Trigger(robot.pad.get_face_up_button).while_true(robot.drive.go("normal"))
        robot.page.hint("Drive", "face_up")
        robot.page.publish(robot.nt)
        assert [c.get("hint", False) for c in robot.page.to_dict()["controls"]] == [False, False, True]
        for mode in (hal.RobotMode.UTILITY, hal.RobotMode.TELEOPERATED):
            robot.mode(mode)
            robot.sim.set_face_up_button(True)
            robot.loops(2)
            assert robot.drive.output == "normal"
            robot.sim.set_face_up_button(False)
            robot.loops(2)
            assert robot.drive.output != "normal"

    def test_the_ones_in_use_are_said_only_for_the_open_page(self, make):
        """In any mode, by the number given, and a stick only once it's really moved."""
        robot = make()
        page = Page("mine", "Mine")
        page.row(label("X"))
        page.hint("No number", "face_up", controller="driver")
        page.hint("Lights", "face_up", controller="driver", port=0)
        page.hint("Drive", "left_stick_move")
        page.hint("Shoot", "right_trigger")
        page.hint("Not plugged in", "face_up", controller=1)
        page.publish(robot.nt)
        robot.mode(hal.RobotMode.TELEOPERATED)

        def state():
            robot.loops(2)
            return json.loads(robot.state.get())

        robot.sim.set_face_up_button(True)
        assert "pressed" not in state()
        robot.open("mine")
        assert state() == {"page": "mine", "pressed": [1]}
        robot.sim.set_face_up_button(False)
        robot.sim.set_left_x(0.1)
        assert state() == {}
        robot.sim.set_left_x(-0.5)
        robot.sim.set_right_trigger_axis(0.9)
        assert state() == {"page": "mine", "pressed": [2, 3]}
        robot.plug_in(False)
        assert state() == {}
        page.withdraw()
        robot.plug_in()
        assert state() == {}

    def test_beside_controls_they_count_after_them(self, make):
        robot = make()
        robot.page.hint("Lights", "face_up")
        robot.page.publish(robot.nt)
        robot.sim.set_face_up_button(True)
        robot.loops(2)
        state = json.loads(robot.state.get())
        assert (state["phase"], state["pressed"]) == ("ready", [2])

    def test_mistakes(self):
        page = Page("intake", "Intake")
        for wrong, says in [
            ({"title": " "}, "needs a title"),
            ({"button": "A"}, "no button 'A'"),
            ({"how": "wiggle"}, "how is press"),
            ({"controller": 6}, "numbered 0 to 5"),
            ({"controller": " "}, "number or its name"),
            ({"controller": "driver", "port": 6}, "numbered 0 to 5"),
            ({"controller": 1, "port": 1}, "the number once"),
        ]:
            with pytest.raises(PageError, match=says):
                page.hint(**{"title": "X", "button": "face_down"} | wrong)
        assert page.hints == []


def test_a_controller_with_a_name(make):
    robot = make(ready=False)
    page = Page("named", "Named")
    page.row(label("X"))
    button = controller_button(0, "face_down", name="driver")
    page.control("Up", robot.arm.go("x"), button=button, limit_s=5)
    assert page.to_dict()["controls"][0]["controller"]["name"] == "driver"
    page.publish(robot.nt)
    robot.mode()
    robot.open("named")
    robot.a()
    assert robot.says == ("running", "Up. Let go of A on the driver controller to stop")
    robot.plug_in(False)
    assert robot.says[1] == "Its controller was unplugged. Plug in the driver controller (0)"
    page.withdraw()


class TestMistakes:
    def test_in_a_control(self, make):
        robot = make(ready=False)
        page, a = Page("bad", "Bad"), controller_button(0, "face_down")
        with pytest.raises(PageError, match="has no subsystem"):
            page.control("X", commands2.InstantCommand(), button=a, limit_s=5)
        for limit in (0, 601):
            with pytest.raises(PageError, match="limit_s"):
                page.control("X", robot.arm.go("x"), button=a, limit_s=limit)
        with pytest.raises(PageError, match="needs a title"):
            page.control(" ", robot.arm.go("x"), button=a, limit_s=5)
        command = robot.arm.go("x")
        page.control("X", command, button=a, limit_s=5)
        with pytest.raises(PageError, match="A on controller 0 is already for 'X'"):
            page.control("Y", robot.arm.go("y"), button=controller_button(0, "face_down"), limit_s=5)
        with pytest.raises(PageError, match="Make a new one for the page"):
            page.control("Y", command, button=controller_button(0, "face_up"), limit_s=5)
        page.idle(robot.arm.go("idle"))
        with pytest.raises(PageError, match="it has one already"):
            page.idle(robot.arm.go("idle"))

    def test_after_publishing(self, make):
        robot = make(ready=False)
        with pytest.raises(PageError, match="before publishing"):
            robot.page.control("X", robot.arm.go("x"), button=controller_button(0, "face_up"), limit_s=5)
