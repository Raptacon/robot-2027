"""Sample checklists, for trying a dashboard's checklist screen alone.

The lists are written with ``raptaboardlib`` as a team's own would be, and
read real sensor objects (:class:`SampleSensors`). In the simulator a script sets
them, so a run goes quickly. To set them yourself in its window, pick Off in the
chooser ``/Tunables/DashTest/PretendHands``, there or in a dashboard (where it's a
dropdown, like ``Auto mode``). DIO 0 to 3 are 0 when they're blocked or pressed. The checks don't mind which way
round a sensor reads: what it reads when its step opens is released.

- **Lower beam:** DIO 0.
- **Upper beam:** DIO 1.
- **Hood's lower switch:** DIO 2.
- **Intake sensor:** DIO 3.
- **Wheel:** the encoder on DIO 4 and 5, 2048 counts a turn.
- **Hood's top switch:** DIO 6. It's normally closed: 0 until the hood is at the top, and 1 if its wire breaks.
- **Hood's angle:** the encoder on DIO 7 and 8, 2048 counts a turn of the hood.
- **Feeder's motor:** whether it answers on CAN. It's only made up, so the script alone changes it.

The script, :class:`SimHands`, plays the person at the robot: it sets each step's input 1 to 2 s after the step
starts. Some steps then fail on the first try, so "Try again" can be tried too:

- The upper beam flickers as a loose wire would, and its step has a guard for that.
- The feeder's motor and the hood's top switch each have a loose wire too. Those steps go on until you answer, so wait
  about 5 s: the message says what was seen. One dropout is enough to fail, even if all is well again.
- The intake sensor is stuck on, so its step waits for it to be cleared and runs out of time.
- The wheel never turns, so its step runs out of time.

The check of the CAN bus itself always passes here, as the simulator has no CAN errors.

The robot also checks its own battery voltage once it's on. In the simulator
that's 12 V unless you change it.

Three steps need no sensor: connect the Driver Station before the sensors, enable the robot
right before the first motor, and disable it after the last. Each passes by itself as soon as robot code sees it, so nobody has
to tap anything. The others wait for Next once they pass, so you see that they did.

The flywheel's steps run a motor, a simulated one (:class:`SampleFlywheel`), so they need a
controller 0 and the robot enabled in Utility mode. With no controller, drag "Keyboard 0" onto
Joystick 0 in the sim's window: A is then the Z key and B the X key. The pretend hands don't hold the
button, as holding it is what there is to try. B is a normal button, which spins the same
flywheel at 1000 rpm in any mode: during these steps it does nothing. "Also started: IntakeRun" is
right too: that command of ``dashboard_test_topics.py`` starts by itself every 4 s, and isn't the flywheel's.

The intake's wheel step has a page of its own (:func:`intake_page`), which its
"Open page" button shows. Turn on ``/DashTest/ShowPage`` to have the robot open the
other one, :func:`sample_page`.

The page "Sample flywheel" (:func:`flywheel_page`) runs the same flywheel from the controller while it's
the page open in raptaboard, at the speed set on its slider: hold A, or press X (the C key) for on and off.

"Sample hints" (:func:`hints_page`) runs nothing itself. It says what two normal buttons do, which work with
or without it.

Nothing here moves a real robot.
"""

import time
from collections.abc import Callable
from typing import Any

import commands2
import ntcore
import telemetry
import tunables
import wpilib
from commands2.button import Trigger
from wpilib.simulation import DIOSim, QuadratureEncoderSim

from raptaboardlib import (
    Checklist,
    Page,
    Raptaboard,
    beam_break,
    check_while,
    choices,
    controller_button,
    gauge,
    graph,
    line,
    moved,
    no_can_errors,
    no_dropouts,
    no_flicker,
    number,
    pressed,
    seen,
    sensor_wiring,
    slider,
    start_from_cleared,
    step,
    switch,
    table,
    text,
    through_range,
    toggle_button,
    toggle_key,
    triggered_for,
    watch_until_done,
    within,
)
from raptaboardlib.checklists import READINGS

SHOW_PAGE = "/DashTest/ShowPage"
"""Turn this on and the robot opens the sample page, then turns it off again."""

FLYWHEEL = "DashTest/Flywheel"
"""The flywheel's speed is under ``/Telemetry/`` with this name, and the speed to spin at under ``/Tunables/``."""

PRETEND_HANDS = "DashTest/PretendHands"
"""A chooser under ``/Tunables/``. On, as it starts, a script sets the simulated inputs. Off, they're yours.

It isn't a plain true or false, as the sim's window can't open one of those, only a chooser.
"""

ENABLE = """1. Pick Utility mode in the Driver Station
2. Check that everyone is clear of the robot
3. Click Enable in the Driver Station"""
"""What to do before the first motor."""

COUNTS_PER_TURN = 2048
"""Each encoder's pulses in one turn."""


class SampleSensors:
    """The sensors the lists check. A team's own are usually in its subsystems.

    The beams and the hood's lower switch pull their input low (false) when
    they're blocked or pressed, so each is read with ``not``. The hood's top
    switch is normally closed, so it's the other way round.
    """

    def __init__(self) -> None:
        self.lower_beam = wpilib.DigitalInput(0)
        self.upper_beam = wpilib.DigitalInput(1)
        self.hood_switch = wpilib.DigitalInput(2)
        self.note_sensor = wpilib.DigitalInput(3)
        self.wheel = wpilib.QuadratureEncoder(4, 5)
        self.wheel.set_distance_per_pulse(1.0 / COUNTS_PER_TURN)
        self.top_switch = wpilib.DigitalInput(6)
        self.hood = wpilib.QuadratureEncoder(7, 8)
        self.hood.set_distance_per_pulse(360.0 / COUNTS_PER_TURN)
        self.feeder_answers = True
        """Whether the feeder's made-up motor answers on CAN. A real one's library says so."""

    def lower_blocked(self) -> bool:
        """Whether something is in the feeder's lower beam."""
        return not self.lower_beam.get()

    def upper_blocked(self) -> bool:
        """Whether something is in the feeder's upper beam."""
        return not self.upper_beam.get()

    def hood_pressed(self) -> bool:
        """Whether the hood is on its lower limit switch."""
        return not self.hood_switch.get()

    def hood_at_top(self) -> bool:
        """Whether the hood has opened its top switch. A broken wire reads the same."""
        return self.top_switch.get()

    def hood_degrees(self) -> float:
        """The hood's angle (degrees), from 0 at the bottom."""
        return self.hood.get_distance()

    def note_seen(self) -> bool:
        """Whether something is in front of the intake's sensor."""
        return not self.note_sensor.get()

    def wheel_turns(self) -> float:
        """How far the intake's wheel has turned (turns)."""
        return self.wheel.get_distance()

    def battery_volts(self) -> float:
        """The battery's voltage as the robot measures it (V)."""
        return wpilib.RobotController.get_battery_voltage()


class SampleFlywheel(commands2.Subsystem):
    """A made-up flywheel: its motor and its speed are only numbers. A team's own would set a real motor's volts."""

    RPM_PER_VOLT = 500.0
    """How fast it ends up for each volt."""
    CATCH_UP_S = 0.4
    """How long it takes to get about two thirds of the way to a new speed (s)."""

    def __init__(self) -> None:
        super().__init__()
        self.set_name("Flywheel")
        self.volts = 0.0
        self._rpm = 0.0
        self.setpoint = tunables.add_double(f"{FLYWHEEL}/setpoint", 2000.0)
        """How fast :meth:`follow_setpoint` spins (rpm), set on a dashboard."""

    def rpm(self) -> float:
        """How fast it spins (rpm)."""
        return self._rpm

    def periodic(self) -> None:
        """Turn the made-up motor for one 20 ms loop."""
        self._rpm += (self.volts * self.RPM_PER_VOLT - self._rpm) * 0.02 / self.CATCH_UP_S
        telemetry.log_unit(f"{FLYWHEEL}/speed", self._rpm, "rpm")

    def spin_at(self, rpm: float) -> commands2.Command:
        """Spin until the command ends, which stops the motor.

        Args:
            rpm: How fast.
        """
        return self._spin(lambda: rpm).with_name(f"Flywheel at {rpm:g} rpm")

    def follow_setpoint(self) -> commands2.Command:
        """Spin at the dashboard's setpoint, also as it changes, until the command ends."""
        # A dashboard can send any number: what's safe is decided here.
        return self._spin(lambda: min(max(0.0, self.setpoint.get()), 6000.0)).with_name("Flywheel at the setpoint")

    def _spin(self, rpm: Callable[[], float]) -> commands2.Command:
        def spin() -> None:
            self.volts = rpm() / self.RPM_PER_VOLT

        def stop() -> None:
            self.volts = 0.0

        return self.run_end(spin, stop)


# What the person at the robot does, from the time since the step started (s) and which try it is, from 1.


def blocked(seconds: float, tries: int) -> bool:
    """A hand in the beam for 4 s of every 8, from 2 s on."""
    return 2.0 <= seconds % 8.0 < 6.0


def loose_wire(seconds: float, tries: int) -> bool:
    """Like :func:`blocked`, but it flickers ten times a second on odd tries."""
    return blocked(seconds, tries) and (tries % 2 == 0 or int(seconds * 20.0) % 2 == 0)


def tapped(seconds: float, tries: int) -> bool:
    """A switch pressed for 1 s of every 8, from 2 s on."""
    return 2.0 <= seconds % 8.0 < 3.0


def stuck(seconds: float, tries: int) -> bool:
    """Reads blocked from the start on odd tries."""
    return tries % 2 == 1 or blocked(seconds, tries)


def turned(seconds: float, tries: int) -> float:
    """A wheel's turns: still on odd tries, else half a turn a second from 1 s on, a bit past one turn."""
    return 0.0 if tries % 2 == 1 else min(max(0.0, seconds - 1.0) / 2.0, 1.25)


def raised(seconds: float, tries: int) -> float:
    """The hood's angle (degrees): up to 40 in 4 s, from 1 s on, and it stays there."""
    return min(max(0.0, seconds - 1.0) * 10.0, 40.0)


def drops_out(seconds: float, tries: int) -> bool:
    """A wire that's loose for a moment, twice, as someone moves it on odd tries: 3 s and 4 s after the start."""
    return tries % 2 == 1 and (3.0 <= seconds < 3.1 or 4.0 <= seconds < 4.2)


class SimHands:
    """The person at the robot, in the simulator: sets the inputs that each step waits for.

    It only watches which step the run is at, as raptaboard sends it. The lists know nothing about it.

    Args:
        sensors: The sensors to act on.
    """

    def __init__(self, sensors: SampleSensors) -> None:
        def set_low(sensor: wpilib.DigitalInput) -> Callable[[bool], None]:
            sim = DIOSim(sensor)
            return lambda on: sim.set_value(not on)

        def drop_feeder(out: bool) -> None:
            sensors.feeder_answers = not out

        wheel, hood = QuadratureEncoderSim(sensors.wheel), QuadratureEncoderSim(sensors.hood)
        top = DIOSim(sensors.top_switch)
        self._acts = {
            "lower-beam": (blocked, set_low(sensors.lower_beam)),
            "upper-beam": (loose_wire, set_low(sensors.upper_beam)),
            "feeder-wires": (drops_out, drop_feeder),
            "hood": (tapped, set_low(sensors.hood_switch)),
            "hood-top": (blocked, top.set_value),
            "hood-range": (raised, hood.set_distance),
            "hood-wires": (drops_out, top.set_value),
            "note-sensor": (stuck, set_low(sensors.note_sensor)),
            "wheel": (turned, wheel.set_distance),
        }
        self._was: dict[str, float | bool] = {}
        self._at: tuple[Any, Any, Any] | None = None
        self._began = 0.0

    def periodic(self, run: dict[str, Any], now: float) -> None:
        """Set the inputs. Call this every loop, before the step's check looks at them.

        Args:
            run: The run that's going (:attr:`Raptaboard.run`), or empty.
            now: The time (s).
        """
        at = None
        if run.get("open"):
            at = (run.get("id"), run.get("turn"), run.get("step"))
        if at != self._at:
            self._at, self._began = at, now
        for name, (act, write) in self._acts.items():
            tries = 1 + sum(result["step"] == name for result in run.get("results", []))
            # Between tries it's ready for the next one: a stuck sensor reads wrong before its step too.
            value = act(now - self._began if at is not None and at[2] == name else 0.0, tries)
            if self._was.get(name) != value:
                self._was[name] = value
                write(value)

    def let_go(self) -> None:
        """Stop acting: every input goes back to clear once, and is then left alone."""
        if self._was:
            for _, write in self._acts.values():
                write(False)
        self._was.clear()
        self._at = None


def flywheel_checklist(flywheel: SampleFlywheel, can_move: Callable[[], bool]) -> Checklist:
    """The steps that run a motor: one held, and one that a press turns on and off.

    Args:
        flywheel: What to spin.
        can_move: Reads whether the robot is enabled in Utility mode.
    """
    a = controller_button(0, wpilib.Gamepad.Button.FACE_DOWN)
    readings = f"{READINGS}/sample-flywheel"
    checklist = Checklist(
        "sample-flywheel",
        "Flywheel",
        when="repair",
        version="0",
        text="Runs a simulated motor. It needs controller 0, and the robot enabled in Utility mode.",
        skip_reasons=["No controller here"],
    )
    checklist.watch(
        "enable",
        "Enable the robot in Utility mode",
        seen(can_move, ENABLE, measured=lambda: "enabled"),
        "It goes on by itself once the robot is enabled.",
    )
    checklist.run(
        "spin",
        "Spin to 2000 rpm",
        flywheel.spin_at(2000),
        "Hands clear. Hold A, watch the graph settle, then let go to stop it and answer.",
        button=a,
        check=within(flywheel.rpm, 2000, tolerance=50, for_s=1.0, unit="rpm"),
        limit_s=15.0,
        ask="Did the graph settle at 2000 rpm without swinging?",
        widgets=[
            graph(f"{readings}/spin", title="Speed", unit="rpm", size=(4, 2)),
            number(f"{readings}/spin", title="Now", unit="rpm", font_size=32.0),
        ],
    )
    checklist.run(
        "listen",
        "Listen to it at 1000 rpm",
        flywheel.spin_at(1000),
        "Press A to start it and again to stop it, so your hands are free. It stops by itself after 30 s.",
        button=a,
        toggle=True,
        limit_s=30.0,
        ask="Did it run without rattling?",
    )
    return checklist


def sample_checklist(
    sensors: SampleSensors,
    flywheel: SampleFlywheel,
    connected: Callable[[], bool],
    enabled: Callable[[], bool],
    can_move: Callable[[], bool],
) -> Checklist:
    """The list to start: a check after a match, with four subsystems' lists in it.

    Args:
        sensors: The sensors to check.
        flywheel: The flywheel to spin.
        connected: Reads whether the Driver Station is connected.
        enabled: Reads whether the robot is enabled.
        can_move: Reads whether it's enabled in Utility mode, for the motors.
    """
    feeder = Checklist(
        "sample-feeder",
        "Feeder",
        when="repair",
        version="0",
        text="Its two beam breaks and its motor's wires. Best with two people: one at the robot, one here.",
        skip_reasons=["Feeder is off the robot"],
    )
    feeder.watch(
        "lower-beam",
        "Block the lower beam",
        beam_break(sensors.lower_blocked),
        "One person holds a hand in the beam, the other watches here.",
        ask="Is your hand in the beam, and does the light say broken?",
    )
    feeder.watch(
        "upper-beam",
        "Block the upper beam",
        # Only looking for a beam that breaks and clears isn't enough here: flickering fails it too.
        check_while(beam_break(sensors.upper_blocked), no_flicker(sensors.upper_blocked, changes=6, within_s=1.0)),
        "The pretend hands' first try has a loose wire: it fails, then works.",
        ask="Is your hand in the beam, and does the light say broken?",
    )
    feeder.watch(
        "feeder-wires",
        "Move the feeder motor's wires",
        watch_until_done(
            no_can_errors(wpilib.CANPort.CAN_S0),
            no_dropouts(lambda: sensors.feeder_answers, "The feeder's motor"),
        ),
        "One section at a time. The pretend hands' first try finds a loose one after 3 s. Going on moving them doesn't "
        "undo that: answer, and try again.",
        ask="Have you moved all of them?",
    )

    hood = Checklist(
        "sample-hood",
        "Hood",
        when="repair",
        version="0",
        text="Its two limit switches, its range and a switch's wires. Everything is moved by hand.",
    )
    hood.watch(
        "hood",
        "Press the hood's lower limit switch",
        pressed(sensors.hood_pressed, sticky=True),
        "One person can do this one: the question comes afterwards.",
        ask="Did the light say pressed only while you pressed it?",
    )
    hood.watch(
        "hood-top",
        "Hold the hood at the top",
        # The check's own words, for a switch that nobody presses by hand.
        triggered_for(
            sensors.hood_at_top,
            0.5,
            title="Top switch",
            on="at the top",
            off="away",
            trigger="Push the hood to the top",
            hold="Keep it there",
        ),
        "Half a second without a break. This switch is normally closed.",
    )
    hood.watch(
        "hood-range",
        "Move the hood from the bottom to the top",
        through_range(sensors.hood_degrees, 2, 38, unit="°"),
        "The message shows how far it has been, so a hood that sticks shows.",
        limit_s=30.0,
    )
    hood.watch(
        "hood-wires",
        "Move the top switch's wires",
        sensor_wiring(sensors.hood_at_top),
        "Keep the hood away from the top. The switch is closed, so a loose wire opens it. The pretend hands' first try "
        "finds one after 3 s.",
        ask="Have you moved all of them?",
    )

    intake = Checklist(
        "sample-intake",
        "Intake",
        when="repair",
        version="0",
        text="Its sensor, wheel and belts. Everything is moved by hand.",
    )
    intake.watch(
        "note-sensor",
        "Block the intake's sensor",
        start_from_cleared(
            beam_break(sensors.note_seen, sticky=True),
            lambda: not sensors.note_seen(),
            "Take everything out of the intake",
        ),
        "The pretend hands' first try is stuck on blocked, so it's never cleared and runs out of time.",
        limit_s=15.0,
        ask="Did the light say broken only while you blocked it?",
    )
    intake.watch(
        "wheel",
        "Turn the intake's wheel by hand",
        moved(sensors.wheel_turns, at_least=1.0, unit="turns"),
        "A full turn or more, then Next. The pretend hands don't move it on the first try, so it runs out of time.",
        limit_s=30.0,
        # Two at once. The topic is what the check reads: how far since the step began.
        widgets=[
            graph(f"{READINGS}/sample-intake/wheel", title="Position", unit="turns", size=(4, 2)),
            number(f"{READINGS}/sample-intake/wheel", title="Turned", unit="turns", font_size=32.0),
        ],
        # The same with more room, for the main window.
        page=intake_page(),
    )
    intake.confirm("belts", "Belts are tight", "Push each belt with a finger: it gives about a centimeter.")

    after_match = Checklist(
        "sample-after-match",
        "After match (sample)",
        when="match",
        version="1",
        text="Pretend sensors and a pretend flywheel. Put the robot on blocks anyway, for the habit.",
    )
    after_match.confirm("loose", "Nothing loose or bent", "Walk round the robot. Look at the bumpers, belts and wires.")
    after_match.enter(
        "resting",
        "Battery's resting voltage",
        "Unplug the battery and read it from the battery beak.",
        unit="V",
        low=0,
        high=15,
    )
    after_match.watch(
        "connect",
        "Power on and connect",
        seen(connected, "Waiting for the Driver Station", measured=lambda: "connected"),
        "Passes by itself once the Driver Station is connected, so at once if it already is.",
    )
    after_match.watch(
        "powered",
        "Battery voltage with the robot on",
        within(sensors.battery_volts, 12.5, tolerance=0.7, for_s=1.0, unit="V"),
        "The robot reads its own voltage. Low here but fine on the beak: check the battery's cables and the breaker.",
        limit_s=10.0,
    )
    after_match.sublist(feeder)
    after_match.sublist(hood)
    after_match.sublist(intake)
    after_match.sublist(flywheel_checklist(flywheel, can_move))
    after_match.watch(
        "disable",
        "Disable the robot",
        seen(lambda: not enabled(), "Disable the robot", measured=lambda: "disabled"),
        "Passes by itself, so at once if it already is.",
    )
    after_match.enter("remember", "Anything for the next match?", words=True, skip_reasons=["Nothing to add"])
    after_match.enter("battery", "Enter battery number", "The one that goes in next.", low=1, high=99)
    # raptaboard keeps the run, so a list can go on, and end, with the robot off.
    after_match.confirm("swap", "Turn the robot off and change the battery", "The list is still here with it off.")
    return after_match


def intake_page() -> Page:
    """The page that goes with the intake's wheel step. It has values only while that step is up."""
    page = Page("sample-intake", "Intake wheel")
    page.row(
        graph(f"{READINGS}/sample-intake/wheel", title="Position", unit="turns", size=(6, 4)),
        number(f"{READINGS}/sample-intake/wheel", title="Turned", unit="turns", size=(3, 2), font_size=48.0),
    )
    return page


def sample_page() -> Page:
    """A page for raptaboard's Robot pages, on topics from ``dashboard_test_topics.py``."""
    page = Page("sample-page", "Sample page")
    page.row(graph("/DashTest/Sine", title="Sine", size=(5, 3)), number("/DashTest/Sine", title="Now"))
    page.row(
        toggle_button("/DashTest/Toggle", title="Toggle", size=(2, 1)),
        switch("/DashTest/Toggle", title="The same, as a switch", size=(2, 1)),
        slider("/DashTest/Setpoint", 0, 100, title="Setpoint", size=(3, 1)),
        text("/DashTest/SetpointEcho", title="What the robot got", size=(2, 1)),
    )
    page.row(table("/DashTest/ModuleOffsets", title="Module offsets", size=(5, 2)))
    page.deck(
        toggle_key("/DashTest/Toggle", "Toggle"),
        choices("/DashTest/Setpoint", {"Off": 0, "Half": 50, "Full": 100}),
        number("/DashTest/Sine", title="Sine", optional=True),
        graph("/DashTest/Sine", title="Sine", size=(3, 2), optional=True),
    )
    return page


def flywheel_page(flywheel: SampleFlywheel) -> Page:
    """A page that runs the flywheel from controller 0 while it's open.

    Args:
        flywheel: What to spin.
    """
    speed, setpoint = f"/Telemetry/{FLYWHEEL}/speed", f"/Tunables/{FLYWHEEL}/setpoint"
    page = Page("sample-flywheel", "Sample flywheel")
    page.row(
        graph(speed, line(setpoint, "Setpoint"), title="Speed", size=(6, 3), time_displayed=30.0),
        gauge(speed, 0, 6000, title="Now", size=(3, 3)),
    )
    page.row(slider(setpoint, 0, 6000, title="Setpoint (rpm)", size=(9, 1)))
    page.deck(choices(setpoint, {"Off": 0, "2000": 2000, "4000": 4000}), step(setpoint, 100, 0, 6000))
    page.control(
        "Spin at the setpoint",
        flywheel.follow_setpoint(),
        button=controller_button(0, wpilib.Gamepad.Button.FACE_DOWN),
        limit_s=60.0,
    )
    page.control(
        "Keep it spinning",
        flywheel.follow_setpoint(),
        button=controller_button(0, wpilib.Gamepad.Button.FACE_LEFT),
        limit_s=120.0,
        toggle=True,
    )
    return page


def hints_page() -> Page:
    """A page that only says what the robot's own buttons do. :class:`SampleChecklists` binds them."""
    speed = f"/Telemetry/{FLYWHEEL}/speed"
    page = Page("sample-hints", "Sample hints")
    page.row(graph(speed, title="Flywheel", size=(6, 3), time_displayed=30.0), gauge(speed, 0, 6000, size=(3, 3)))
    page.hint("Flywheel at 1000 rpm", wpilib.Gamepad.Button.FACE_RIGHT, controller=0, name="driver", how="hold")
    page.hint("Flywheel at 3000 rpm", wpilib.Gamepad.Axis.RIGHT_TRIGGER, controller=1, name="mechanisms")
    return page


class SampleChecklists:
    """Puts the sample list on the dashboard, and suggests it each time the robot is disabled after being enabled.

    Args:
        rb: The robot's raptaboard. Update it after :meth:`periodic`, every loop.
        pretend_hands: Whether the script sets the simulated inputs at first.
    """

    def __init__(self, rb: Raptaboard, *, pretend_hands: bool = True) -> None:
        self._rb = rb
        self._connected = False
        self._was_enabled = False
        self.sensors = SampleSensors()
        self._hands = SimHands(self.sensors) if wpilib.RobotBase.is_simulation() else None
        self._pretend: tunables.Selectable[bool] = tunables.Selectable()
        self._pretend.add("Off", False)
        self._pretend.add("On", True)
        self._pretend.set_default("On" if pretend_hands else "Off")
        tunables.publish(PRETEND_HANDS, self._pretend)
        self.flywheel = SampleFlywheel()
        # Normal buttons, as most teams bind them: they work in every mode. hints_page says what they do.
        driver, mechanisms = wpilib.Gamepad(0), wpilib.Gamepad(1)
        Trigger(driver.get_face_right_button).while_true(self.flywheel.spin_at(1000))
        Trigger(lambda: mechanisms.is_connected() and mechanisms.get_right_trigger() > 0.5).while_true(
            self.flywheel.spin_at(3000)
        )
        self.list = sample_checklist(
            self.sensors,
            self.flywheel,
            lambda: self._connected,
            lambda: self._was_enabled,
            wpilib.RobotState.is_utility_enabled,
        )
        rb.add(self.list)
        self.page = sample_page()
        rb.add(self.page)
        self.flywheel_page = flywheel_page(self.flywheel)
        rb.add(self.flywheel_page)
        self.hints_page = hints_page()
        rb.add(self.hints_page)
        self._show_page = ntcore.NetworkTableInstance.get_default().get_boolean_topic(SHOW_PAGE).get_entry(False)
        self._show_page.set(False)

    def periodic(self, *, enabled: bool, connected: bool) -> None:
        """Do the robot's part of the list that's running. Call this every loop.

        Args:
            enabled: Whether the robot is enabled.
            connected: Whether the Driver Station is connected.
        """
        self._connected = connected
        if self._was_enabled and not enabled:
            self._rb.offer(self.list)
        self._was_enabled = enabled
        if self._show_page.get():
            self._show_page.set(False)
            self._rb.select_tab(self.page)
        if self._hands is not None and self._pretend.get_selected():
            self._hands.periodic(self._rb.run, time.monotonic())
        elif self._hands is not None:
            self._hands.let_go()
