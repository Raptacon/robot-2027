"""
SDL2 controller bridge for macOS WPILib simulation.

Problem
-------
The WPILib sim GUI uses GLFW for joystick input.  On macOS, Apple's Game
Controller framework claims Xbox and PlayStation controllers at the OS level,
preventing GLFW from reading their axes or buttons (it reports 0 for both).
This makes physical controllers unusable in the simulator on Mac.

Solution
--------
SDL2 has native support for macOS's Game Controller framework and can read
these controllers correctly.  This module spawns a daemon thread that:

1. Initializes SDL2 and discovers connected game controllers.
2. Maps each controller to a WPILib joystick port (first → port 0, second → port 1).
3. Polls controller state at ~100 Hz and writes it to the HAL sim via
   ``hal.simulation`` functions.

The bridge writes directly to the HAL joystick data, bypassing the sim GUI's
GLFW-based joystick handling entirely.

Important
---------
**Do NOT assign the controller in the sim GUI's System Joystick panel.**
If a controller is assigned there, the sim GUI will overwrite the HAL data
with GLFW's empty values each tick, cancelling out the bridge's writes.

If no physical controllers are detected, the bridge exits silently and the
sim GUI's virtual joystick (keyboard-driven) panel continues to work normally.

Requirements
------------
macOS only.  Install with::

    pip install pysdl2 pysdl2-dll

These are listed in ``requirements.txt`` with ``sys_platform == "darwin"``
markers so they only install on Mac.

Not needed on Windows or Linux where GLFW reads controllers correctly.
"""

import sys
import threading
import time

import hal
import hal.simulation
import wpilib


def start_controller_bridge() -> None:
    """Start the SDL2 controller bridge if running on macOS.

    Safe to call on any platform — returns immediately on non-Mac systems.
    Called once from ``robot.py``'s ``simulation_init``.
    """
    if sys.platform != "darwin":
        return

    try:
        import sdl2
    except ImportError:
        wpilib.report_warning(
            "pysdl2 not installed — Xbox controller input in sim requires 'pip install pysdl2 pysdl2-dll' on macOS"
        )
        return

    # --- Mapping tables: SDL2 game controller → WPILib XboxController ---

    # SDL2 axis constant → WPILib axis index (``XboxController.Axis``)
    axis_map = {
        sdl2.SDL_CONTROLLER_AXIS_LEFTX: 0,  # LEFT_X
        sdl2.SDL_CONTROLLER_AXIS_LEFTY: 1,  # LEFT_Y
        sdl2.SDL_CONTROLLER_AXIS_RIGHTX: 2,  # RIGHT_X
        sdl2.SDL_CONTROLLER_AXIS_RIGHTY: 3,  # RIGHT_Y
        sdl2.SDL_CONTROLLER_AXIS_TRIGGERLEFT: 4,  # LEFT_TRIGGER
        sdl2.SDL_CONTROLLER_AXIS_TRIGGERRIGHT: 5,  # RIGHT_TRIGGER
    }

    # SDL2 button constant → WPILib button index (``XboxController.Button``, 0-based).
    # RobotPy 2027's Xbox layout also has the D-pad as buttons 11 to 14.
    button_map = {
        sdl2.SDL_CONTROLLER_BUTTON_A: 0,
        sdl2.SDL_CONTROLLER_BUTTON_B: 1,
        sdl2.SDL_CONTROLLER_BUTTON_X: 2,
        sdl2.SDL_CONTROLLER_BUTTON_Y: 3,
        sdl2.SDL_CONTROLLER_BUTTON_BACK: 4,  # VIEW
        sdl2.SDL_CONTROLLER_BUTTON_GUIDE: 5,  # XBOX
        sdl2.SDL_CONTROLLER_BUTTON_START: 6,  # MENU
        sdl2.SDL_CONTROLLER_BUTTON_LEFTSTICK: 7,
        sdl2.SDL_CONTROLLER_BUTTON_RIGHTSTICK: 8,
        sdl2.SDL_CONTROLLER_BUTTON_LEFTSHOULDER: 9,
        sdl2.SDL_CONTROLLER_BUTTON_RIGHTSHOULDER: 10,
        sdl2.SDL_CONTROLLER_BUTTON_DPAD_UP: 11,
        sdl2.SDL_CONTROLLER_BUTTON_DPAD_DOWN: 12,
        sdl2.SDL_CONTROLLER_BUTTON_DPAD_LEFT: 13,
        sdl2.SDL_CONTROLLER_BUTTON_DPAD_RIGHT: 14,
    }

    # D-pad buttons for POV conversion (up, down, left, right order)
    dpad_buttons = [
        sdl2.SDL_CONTROLLER_BUTTON_DPAD_UP,
        sdl2.SDL_CONTROLLER_BUTTON_DPAD_DOWN,
        sdl2.SDL_CONTROLLER_BUTTON_DPAD_LEFT,
        sdl2.SDL_CONTROLLER_BUTTON_DPAD_RIGHT,
    ]

    def _dpad_to_pov(up, down, left, right):
        """Convert four d-pad booleans to a HAL POV (centered if released)."""
        pov = hal._wpi_hal.JoystickPOV
        if up and right:
            return pov.RIGHT_UP
        if right and down:
            return pov.RIGHT_DOWN
        if down and left:
            return pov.LEFT_DOWN
        if left and up:
            return pov.LEFT_UP
        if up:
            return pov.UP
        if right:
            return pov.RIGHT
        if down:
            return pov.DOWN
        if left:
            return pov.LEFT
        return pov.CENTERED

    def _bridge_thread():
        sdl2.SDL_SetHint(sdl2.SDL_HINT_JOYSTICK_MFI, b"1")
        sdl2.SDL_Init(sdl2.SDL_INIT_GAMECONTROLLER)

        # Allow time for controller discovery
        for _ in range(20):
            sdl2.SDL_PumpEvents()
            time.sleep(0.05)

        # Open all game-controller-capable devices.
        # First controller → port 0 (driver), second → port 1 (operator).
        controllers = []  # list of (sdl2_gc_handle, wpilib_port)
        for idx in range(sdl2.SDL_NumJoysticks()):
            if not sdl2.SDL_IsGameController(idx):
                continue
            gc = sdl2.SDL_GameControllerOpen(idx)
            if not gc:
                continue
            port = len(controllers)
            gc_name = sdl2.SDL_GameControllerName(gc)
            if gc_name and isinstance(gc_name, bytes):
                gc_name = gc_name.decode()
            wpilib.report_warning(
                f"SDL2 bridge: '{gc_name}' → HAL joystick port {port}. "
                f"Do NOT assign this controller in the sim GUI System Joystick panel."
            )
            hal.simulation.set_joystick_axes_available(port, 6)
            hal.simulation.set_joystick_axes_maximum_index(port, 5)
            hal.simulation.set_joystick_buttons_available(port, 15)
            hal.simulation.set_joystick_buttons_maximum_index(port, 14)
            hal.simulation.set_joystick_povs_available(port, 1)
            hal.simulation.set_joystick_povs_maximum_index(port, 0)
            hal.simulation.set_joystick_is_gamepad(port, True)
            hal.simulation.set_joystick_name(port, gc_name or "SDL2 Controller")
            controllers.append((gc, port))

        if not controllers:
            # No physical controllers found — exit silently so the sim GUI's
            # virtual joystick panel continues to work.
            sdl2.SDL_Quit()
            return

        # Poll loop at ~100 Hz
        while True:
            sdl2.SDL_PumpEvents()

            for gc, port in controllers:
                # Axes (SDL2: -32768..32767 → WPILib: -1.0..1.0)
                for sdl_axis, wpi_axis in axis_map.items():
                    raw = sdl2.SDL_GameControllerGetAxis(gc, sdl_axis)
                    hal.simulation.set_joystick_axis(port, wpi_axis, raw / 32767.0)

                # Buttons
                for sdl_btn, button_index in button_map.items():
                    hal.simulation.set_joystick_button(
                        port, button_index, bool(sdl2.SDL_GameControllerGetButton(gc, sdl_btn))
                    )

                # D-pad → POV angle
                dpad = [bool(sdl2.SDL_GameControllerGetButton(gc, b)) for b in dpad_buttons]
                hal.simulation.set_joystick_pov(port, 0, _dpad_to_pov(*dpad))

            hal.simulation.notify_driver_station_new_data()
            time.sleep(0.01)

    t = threading.Thread(target=_bridge_thread, daemon=True, name="sdl2-controller-bridge")
    t.start()
