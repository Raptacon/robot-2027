"""
Runs the motors of a checklist's ``run`` steps, and keeps everything else off them.

You don't need this file to write a checklist: :meth:`Checklist.run` describes
a step, and :class:`~raptaboard_robot.checkout.Checkout` uses this. A page's
controls (``page_controls.py``) share its :class:`Owner`.

WPILib gives each subsystem one command at a time. While a ``run`` step is up,
one command of ours (:class:`Owner`) has the step's subsystems, and it
refuses to be replaced: a normal button for the same subsystem does nothing,
and its default command stays off. The team's own command runs inside it, only
while the button is held.

This needs ``commands2``. Lists with no ``run`` step don't.
"""

import logging
from collections.abc import Callable, Iterable

import commands2
import wpilib

from raptaboard_robot.checklists import ChecklistError, Step
from raptaboard_robot.controls import ControllerButton, on_controller
from raptaboard_robot.open_step import Hands

LOOPS_WITHOUT_WORD = 3
"""If nobody calls :meth:`Owner.move` any more, the motors stop after this many of the scheduler's loops."""


before_a_step: list[Callable[[], None]] = []
"""Called every loop that a ``run`` step is up, before it takes its subsystems: a page's controls give way to it."""


def may_run() -> bool:
    """Whether motors may be tested now: enabled in Utility mode, away from the field."""
    return wpilib.RobotState.is_utility_enabled() and not wpilib.RobotState.is_fms_attached()


def unplugged(buttons: Iterable[ControllerButton]) -> list[str]:
    """The controllers of `buttons` that aren't plugged in, by number, such as ``the driver controller (0)``."""
    missing = {button.port: button for button in buttons if not button.connected()}
    names = [(port, on_controller(port, missing[port].controller)) for port in sorted(missing)]
    return [f"{name} ({port})" if missing[port].controller else name for port, name in names]


def to_do_first(*buttons: ControllerButton) -> str:
    """What the operator has to do before motors can run, one action on each line. Empty when there's nothing.

    Args:
        buttons: The buttons to use, to ask for their controllers too.
    """
    if wpilib.RobotState.is_fms_attached():
        return "Motors can't be tested on the field: the FMS is connected"
    actions = [f"Plug in {controller}" for controller in unplugged(buttons)]
    if not wpilib.RobotState.is_utility():
        actions.append("Pick Utility mode in the Driver Station")
    if not may_run():
        actions += ["Check that everyone is clear of the robot", "Click Enable in the Driver Station"]
    if len(actions) == 1:
        return actions[0]
    return "\n".join(f"{number}. {action}" for number, action in enumerate(actions, start=1))


class Owner(commands2.Command):
    """Has some subsystems for as long as it's scheduled, and runs the team's commands only when told to.

    Args:
        name: For the scheduler's list of commands.

    Attributes:
        lost: Something other than this file ended it, such as a "cancel all" button.
    """

    def __init__(self, name: str) -> None:
        super().__init__()
        self.set_name(name)
        self._idle: commands2.Command | None = None
        self._loops_left = 0
        self._told: commands2.Command | None = None
        self._running: commands2.Command | None = None
        self._over: commands2.Command | None = None
        self._letting_go = False
        self.lost = False

    def add(self, *commands: commands2.Command, also_own: Iterable[commands2.Subsystem] = ()) -> None:
        """Take commands in, to run with :meth:`move`. From here they only run in this one.

        Args:
            commands: The commands. Their subsystems are owned too.
            also_own: More subsystems to own.

        Raises:
            commands2.IllegalCommandUse: If one is already part of something else.
        """
        commands2.CommandScheduler.get_instance().register_composed_commands(commands)
        self.add_requirements(*also_own, *(each for command in commands for each in command.get_requirements()))

    def set_idle(self, command: commands2.Command) -> None:
        """Run `command` whenever nothing else is told to. It has to be added first."""
        self._idle = command

    def get_interruption_behavior(self) -> commands2.InterruptionBehavior:
        """Refuse any other command that wants these subsystems."""
        return commands2.InterruptionBehavior.CANCEL_INCOMING

    def move(self, command: commands2.Command | None) -> None:
        """Say which command may run. Say it every loop.

        Args:
            command: One that was added. None stops it at the scheduler's next loop.
        """
        self._told = command
        self._loops_left = LOOPS_WITHOUT_WORD if command is not None else 0

    @property
    def finished(self) -> bool:
        """Whether the command it's told to run has ended by itself."""
        return self._told is not None and self._over is self._told

    def release(self) -> None:
        """Give the subsystems back."""
        self._loops_left = 0
        self._letting_go = True
        self.cancel()
        self._letting_go = False
        self.lost = False

    def initialize(self) -> None:
        self._loops_left = 0
        self._running = self._over = None
        self.lost = False

    def execute(self) -> None:
        wanted = self._told if self._loops_left > 0 else self._idle
        self._loops_left = max(0, self._loops_left - 1)
        if wanted is not self._over:
            self._over = None
        if self._running is not None and self._running is not wanted:
            self._stop(interrupted=True)
        if wanted is None or wanted is self._over:
            return
        if self._running is None:
            self._running = wanted
            wanted.initialize()
        wanted.execute()
        if wanted.is_finished():
            # It isn't started again until the button is let go.
            self._stop(interrupted=False)
            self._over = wanted

    def end(self, interrupted: bool) -> None:
        self._stop(interrupted=True)
        self.lost = not self._letting_go

    def _stop(self, *, interrupted: bool) -> None:
        running, self._running = self._running, None
        if running is not None:
            running.end(interrupted)


class Others:
    """The team's own commands that start while motors run here: perhaps their buttons work in every mode.

    Args:
        what: What runs the motors, for the log.
    """

    def __init__(self, what: str) -> None:
        self._what = what
        self._started: list[commands2.Command] = []
        self._listening = False
        self.names: list[str] = []
        """Those pointed out so far."""
        commands2.CommandScheduler.get_instance().on_command_initialize(self._notice)

    def watch(self, on: bool) -> None:
        """Start afresh, or stop looking."""
        self._listening = on
        self._started.clear()
        self.names = []

    def look(self, moving: bool) -> None:
        """Go through what started since the last loop.

        Args:
            moving: Whether motors run here now. Otherwise nothing is pointed out.
        """
        if moving:
            for command in self._started:
                self._point_out(command)
        self._started.clear()

    def _notice(self, command: commands2.Command) -> None:
        if self._listening and not isinstance(command, Owner):
            self._started.append(command)

    def _point_out(self, command: commands2.Command) -> None:
        needs = command.get_requirements()
        if not needs or any(subsystem.get_default_command() is command for subsystem in needs):
            return
        if command.get_name() not in self.names:
            self.names.append(command.get_name())
            logging.warning(
                "%s also started while %s ran motors. If a button did that, make it work only in Teleop",
                command.get_name(),
                self._what,
            )


def in_the_way(owner: Owner) -> str:
    """Why `owner` couldn't be scheduled."""
    scheduler = commands2.CommandScheduler.get_instance()
    for subsystem in owner.get_requirements():
        other = scheduler.requiring(subsystem)
        if other is not None and other.get_interruption_behavior() == owner.get_interruption_behavior():
            return f"{other.get_name()} is using the {subsystem.get_name()}: stop it first"
    return "The robot's commands are turned off"


class Motors:
    """Every ``run`` step's owner, and which one is up."""

    def __init__(self) -> None:
        self._owners: dict[int, Owner] = {}
        self._up: Owner | None = None
        self._others = Others("a checklist's step")

    def add(self, where: str, step: Step) -> None:
        """Get a step ready.

        Args:
            where: The step's list, for the message.
            step: A ``run`` step.

        Raises:
            ChecklistError: If its command is already part of something else.
        """
        if step.moves is None or id(step) in self._owners:
            return
        owner, moves = Owner(f"Checklist: {step.title}"), step.moves
        try:
            owner.add(moves.command, also_own=moves.also_own)
            if moves.idle is not None:
                owner.add(moves.idle)
                owner.set_idle(moves.idle)
        except commands2.IllegalCommandUse as error:
            raise ChecklistError(
                f"{where}, step {step.id!r}: its command (or idle) is used somewhere else too. Make a new one for the step."
            ) from error
        self._owners[id(step)] = owner

    def look(self, step: Step) -> Hands:
        """Take the step's subsystems if they aren't ours yet, and read its button.

        Args:
            step: The ``run`` step that's up.

        Returns:
            What :meth:`OpenStep.update` needs to know.
        """
        assert step.moves is not None
        owner = self._owners[id(step)]
        if self._up is not owner:
            self.release()
            self._up = owner
            self._others.watch(True)
        for give_way in before_a_step:
            give_way()
        button = step.moves.button
        first = to_do_first(button)
        if not may_run():
            self.release()
            return Hands(blocked=first)
        lost = owner.lost
        if not owner.is_scheduled():
            owner.schedule()
            if not owner.is_scheduled():
                return Hands(blocked=in_the_way(owner))
        if first:
            return Hands(blocked=first)
        return Hands(pressed=button.pressed(), stopped=lost, also=tuple(self._others.names))

    def follow(self, step: Step | None, moving: bool) -> None:
        """Do what the run decided. Call this every loop, after :meth:`OpenStep.update`.

        Args:
            step: The step that's up, or None.
            moving: Whether its motors may run.
        """
        owner = None if step is None else self._owners.get(id(step))
        if step is None or step.moves is None or owner is None or owner is not self._up:
            self.release()
            return
        owner.move(step.moves.command if moving else None)
        # Those from this loop count too: a normal button on the step's own button starts its command
        # just before the step sees the press.
        self._others.look(moving)

    def release(self) -> None:
        """Stop, and give the subsystems back to the robot's own commands."""
        self._others.watch(False)
        if self._up is not None and self._up.is_scheduled():
            self._up.release()
        elif self._up is not None:
            self._up.lost = False
        self._up = None
