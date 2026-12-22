"""A game controller that presses its own buttons, for trying a dashboard with none plugged in.

It logs what a WPILib ``DualSenseController`` does (the same ``.type``, names
and ranges), so a dashboard can't tell it from a real one.
"""

import math

import telemetry

BUTTONS = (
    "Cross",
    "Circle",
    "Square",
    "Triangle",
    "Create",
    "PS",
    "Options",
    "L3",
    "R3",
    "L1",
    "R1",
    "DpadUp",
    "DpadRight",
    "DpadDown",
    "DpadLeft",
    "Microphone",
    "Touchpad",
)
"""A DualSense's buttons, in the order they're pressed."""
PRESS_S = 0.5
"""How long each button is held (s)."""
CIRCLE_S = 4.0
"""How long the sticks take to go around (s)."""


class PretendController(telemetry.TelemetryLoggable):
    """A DualSense whose sticks circle, triggers pull in turn, and buttons press one after another."""

    def __init__(self) -> None:
        super().__init__()
        self.seconds = 0.0

    def pressed(self) -> str:
        """The button held now."""
        return BUTTONS[int(self.seconds / PRESS_S) % len(BUTTONS)]

    def get_telemetry_type(self) -> str:
        """The table's ``.type``, a real DualSense's."""
        return "HID:DualSense"

    def log_to(self, table: telemetry.TelemetryTable) -> None:
        """Log every axis (-1 to 1, down positive), trigger (0 to 1) and button."""
        angle = self.seconds * 2.0 * math.pi / CIRCLE_S
        table.log("LeftX", math.cos(angle))
        table.log("LeftY", math.sin(angle))
        table.log("RightX", 0.0)
        table.log("RightY", math.sin(angle))
        table.log("L2", max(0.0, math.sin(angle)))
        table.log("R2", max(0.0, -math.sin(angle)))
        held = self.pressed()
        for name in BUTTONS:
            table.log(name, name == held)
