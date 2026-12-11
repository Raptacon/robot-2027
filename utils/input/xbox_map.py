"""HID accessor tables for Xbox controllers.

Maps canonical input names (matching layout_coords.py XBOX_INPUT_NAMES)
to wpilib.XboxController method calls.  Pure data — no state.
"""

from typing import Callable

import wpilib


# --- Buttons (10) ---
# Each maps input_name -> callable(controller) -> bool
#
# These use raw state accessors (getAButton, etc.) — NOT the edge-detection
# variants (getAButtonPressed/Released).  Raw state is required because
# commands2.Trigger performs its own edge detection each cycle.  The
# pressed/released variants consume the event on read (return True only
# once per transition), which would conflict with Trigger's polling and
# cause missed events.

BUTTON_ACCESSORS: dict[str, Callable[[wpilib.XboxController], bool]] = {
    "a_button": lambda c: c.get_a_button(),
    "b_button": lambda c: c.get_b_button(),
    "x_button": lambda c: c.get_x_button(),
    "y_button": lambda c: c.get_y_button(),
    "left_bumper": lambda c: c.get_left_bumper_button(),
    "right_bumper": lambda c: c.get_right_bumper_button(),
    "back_button": lambda c: c.get_view_button(),
    "start_button": lambda c: c.get_menu_button(),
    "left_stick_button": lambda c: c.get_left_stick_button(),
    "right_stick_button": lambda c: c.get_right_stick_button(),
}


# --- Axes (6) ---
# Each maps input_name -> callable(controller) -> float

AXIS_ACCESSORS: dict[str, Callable[[wpilib.XboxController], float]] = {
    "left_stick_x": lambda c: c.get_left_x(),
    "left_stick_y": lambda c: c.get_left_y(),
    "right_stick_x": lambda c: c.get_right_x(),
    "right_stick_y": lambda c: c.get_right_y(),
    "left_trigger": lambda c: c.get_left_trigger(),
    "right_trigger": lambda c: c.get_right_trigger(),
}


# --- POV (8) ---
# Maps input_name -> the WPILib POV direction it is.

POV_DIRECTION_MAP: dict[str, wpilib.POVDirection] = {
    "pov_up": wpilib.POVDirection.UP,
    "pov_up_right": wpilib.POVDirection.UP_RIGHT,
    "pov_right": wpilib.POVDirection.RIGHT,
    "pov_down_right": wpilib.POVDirection.DOWN_RIGHT,
    "pov_down": wpilib.POVDirection.DOWN,
    "pov_down_left": wpilib.POVDirection.DOWN_LEFT,
    "pov_left": wpilib.POVDirection.LEFT,
    "pov_up_left": wpilib.POVDirection.UP_LEFT,
}


def _rumble_both(c: wpilib.XboxController, v: float) -> None:
    hid = c.get_hid()
    hid.set_rumble(wpilib.GenericHID.RumbleType.LEFT_RUMBLE, v)
    hid.set_rumble(wpilib.GenericHID.RumbleType.RIGHT_RUMBLE, v)


# --- Outputs (3) ---
# Each maps output_name -> callable(controller, value) -> None

OUTPUT_ACCESSORS: dict[str, Callable[[wpilib.XboxController, float], None]] = {
    "rumble_left": lambda c, v: c.get_hid().set_rumble(wpilib.GenericHID.RumbleType.LEFT_RUMBLE, v),
    "rumble_right": lambda c, v: c.get_hid().set_rumble(wpilib.GenericHID.RumbleType.RIGHT_RUMBLE, v),
    "rumble_both": lambda c, v: _rumble_both(c, v),
}


# --- Raw HID channel numbers ---
# Maps input_name -> integer channel for logging/display.
# Axes use GenericHID axis indices, buttons use 1-based button numbers,
# POV uses the angle as the identifier, outputs use rumble type ordinal.

HID_CHANNEL: dict[str, int] = {
    # Axes (GenericHID axis index)
    "left_stick_x": 0,
    "left_stick_y": 1,
    "left_trigger": 2,
    "right_trigger": 3,
    "right_stick_x": 4,
    "right_stick_y": 5,
    # Buttons (1-based)
    "a_button": 1,
    "b_button": 2,
    "x_button": 3,
    "y_button": 4,
    "left_bumper": 5,
    "right_bumper": 6,
    "back_button": 7,
    "start_button": 8,
    "left_stick_button": 9,
    "right_stick_button": 10,
    # POV (angle in degrees)
    "pov_up": 0,
    "pov_up_right": 45,
    "pov_right": 90,
    "pov_down_right": 135,
    "pov_down": 180,
    "pov_down_left": 225,
    "pov_left": 270,
    "pov_up_left": 315,
    # Outputs (rumble type ordinal)
    "rumble_left": 0,
    "rumble_right": 1,
    "rumble_both": 2,
}


# --- Aggregate sets (exported for use by validation.py) ---

ALL_INPUT_NAMES: set[str] = set(BUTTON_ACCESSORS) | set(AXIS_ACCESSORS) | set(POV_DIRECTION_MAP) | set(OUTPUT_ACCESSORS)


def get_input_category(name: str) -> str | None:
    """Return the category of an input name.

    Returns:
        "button", "axis", "pov", "output", or None if unknown.
    """
    if name in BUTTON_ACCESSORS:
        return "button"
    if name in AXIS_ACCESSORS:
        return "axis"
    if name in POV_DIRECTION_MAP:
        return "pov"
    if name in OUTPUT_ACCESSORS:
        return "output"
    return None
