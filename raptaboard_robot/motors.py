"""
Runs the motors of a checklist's ``run`` steps, and keeps everything else off them.

You don't need this file to write a checklist: :meth:`Checklist.run` describes
a step, and :class:`~raptaboard_robot.checkout.Checkout` uses this.

WPILib gives each subsystem one command at a time. While a ``run`` step is up,
one command of ours (:class:`StepOwner`) has the step's subsystems, and it
refuses to be replaced: a normal button for the same subsystem does nothing,
and its default command stays off. The team's own command runs inside it, only
while the button is held.

This needs ``commands2``. Lists with no ``run`` step don't.
"""

import logging

import commands2
import wpilib

from raptaboard_robot.checklists import ChecklistError, Moves, Step
from raptaboard_robot.controls import ControllerButton
from raptaboard_robot.run import Hands

LOOPS_WITHOUT_WORD = 3
"""If :class:`Checkout` stops being called, the motors stop after this many of the scheduler's loops."""


def may_run() -> bool:
    """Whether motors may be tested now: enabled in Utility mode, away from the field."""
    return wpilib.RobotState.is_utility_enabled() and not wpilib.RobotState.is_fms_attached()


def to_do_first(button: ControllerButton | None = None) -> str:
    """What the operator has to do before motors can run, one action on each line. Empty when there's nothing.

    Args:
        button: The step's button, to ask for its controller too.
    """
    if wpilib.RobotState.is_fms_attached():
        return "Motors can't be tested on the field: the FMS is connected"
    actions = []
    if button is not None and not button.connected():
        actions.append(f"Plug in controller {button.port}")
    if not wpilib.RobotState.is_utility():
        actions.append("Pick Utility mode in the Driver Station")
    if not may_run():
        actions += ["Check that everyone is clear of the robot", "Click Enable in the Driver Station"]
    if len(actions) == 1:
        return actions[0]
    return "\n".join(f"{number}. {action}" for number, action in enumerate(actions, start=1))


class StepOwner(commands2.Command):
    """Has a step's subsystems for as long as the step is up, and runs its command only when told to.

    Args:
        title: The step's title, for the scheduler's list of commands.
        moves: The step's command, and what else to own.

    Attributes:
        lost: Something other than this file ended it, such as a "cancel all" button.
    """

    def __init__(self, title: str, moves: Moves) -> None:
        super().__init__()
        self.set_name(f"Checklist: {title}")
        self._command, self._idle = moves.command, moves.idle
        inside = [command for command in (moves.command, moves.idle) if command is not None]
        # From here they only run in this one: scheduling them alone is an error.
        commands2.CommandScheduler.get_instance().register_composed_commands(inside)
        self.add_requirements(*moves.subsystems())
        self._loops_left = 0
        self._running: commands2.Command | None = None
        self._over: commands2.Command | None = None
        self._letting_go = False
        self.lost = False

    def get_interruption_behavior(self) -> commands2.InterruptionBehavior:
        """Refuse any other command that wants these subsystems."""
        return commands2.InterruptionBehavior.CANCEL_INCOMING

    def move(self, on: bool) -> None:
        """Say whether the step's command may run. Say it every loop.

        Args:
            on: False stops it at the scheduler's next loop.
        """
        self._loops_left = LOOPS_WITHOUT_WORD if on else 0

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
        wanted = self._command if self._loops_left > 0 else self._idle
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


class Motors:
    """Every ``run`` step's owner, and which one is up."""

    def __init__(self) -> None:
        self._owners: dict[int, StepOwner] = {}
        self._up: StepOwner | None = None
        self._also: list[str] = []
        self._started: list[commands2.Command] = []
        commands2.CommandScheduler.get_instance().on_command_initialize(self._notice)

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
        try:
            self._owners[id(step)] = StepOwner(step.title, step.moves)
        except commands2.IllegalCommandUse as error:
            raise ChecklistError(
                f"{where}, step {step.id!r}: its command (or idle) is used somewhere else too. Make a new one for the step."
            ) from error

    def look(self, step: Step) -> Hands:
        """Take the step's subsystems if they aren't ours yet, and read its button.

        Args:
            step: The ``run`` step that's up.

        Returns:
            What :meth:`Run.update` needs to know.
        """
        assert step.moves is not None
        owner = self._owners[id(step)]
        if self._up is not owner:
            self.release()
            self._up, self._also = owner, []
        button = step.moves.button
        first = to_do_first(button)
        if not may_run():
            self.release()
            return Hands(blocked=first)
        lost = owner.lost
        if not owner.is_scheduled():
            owner.schedule()
            if not owner.is_scheduled():
                return Hands(blocked=self._in_the_way(owner))
        if first:
            return Hands(blocked=first)
        return Hands(pressed=button.pressed(), stopped=lost, also=tuple(self._also))

    @staticmethod
    def _in_the_way(owner: StepOwner) -> str:
        scheduler = commands2.CommandScheduler.get_instance()
        for subsystem in owner.get_requirements():
            other = scheduler.requiring(subsystem)
            if other is not None and other.get_interruption_behavior() == owner.get_interruption_behavior():
                return f"{other.get_name()} is using the {subsystem.get_name()}: stop it first"
        return "The robot's commands are turned off"

    def follow(self, step: Step | None, moving: bool) -> None:
        """Do what the run decided. Call this every loop, after :meth:`Run.update`.

        Args:
            step: The step that's up, or None.
            moving: Whether its motors may run.
        """
        owner = None if step is None else self._owners.get(id(step))
        if owner is None or owner is not self._up:
            self.release()
            return
        owner.move(moving)
        # Those from this loop count too: a normal button on the step's own button starts its command
        # just before the step sees the press.
        if moving:
            for command in self._started:
                self._point_out(command)
        self._started.clear()

    def release(self) -> None:
        """Stop, and give the subsystems back to the robot's own commands."""
        self._started.clear()
        if self._up is not None and self._up.is_scheduled():
            self._up.release()
        elif self._up is not None:
            self._up.lost = False
        self._up = None

    def _notice(self, command: commands2.Command) -> None:
        if self._up is not None and command is not self._up:
            self._started.append(command)

    def _point_out(self, command: commands2.Command) -> None:
        """Another command started while the step's motors ran: perhaps its button works in every mode."""
        needs = command.get_requirements()
        if not needs or any(subsystem.get_default_command() is command for subsystem in needs):
            return
        if command.get_name() not in self._also:
            self._also.append(command.get_name())
            logging.warning(
                "Checkout: %s also started while a step ran motors. If a button did that, make it work only in Teleop",
                command.get_name(),
            )
