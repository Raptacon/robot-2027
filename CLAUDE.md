# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

FRC Team 3200 (Raptacon) robot code for the 2027 season. Written in Python using RobotPy (WPILib's Python bindings) with the Commands2 framework. The robot will run a 4-module swerve drivetrain (SDS MK4i L2 by default, gearing selectable by preset) with SparkMax motor controllers (REV NEO motors), CTRE CANcoders and a NavX. The controller moves from the roboRIO to SystemCore this season.
Note that wpilib is avaiable in C++, Java and python. Most resources are listed as C++ or java but almost all code transfers to python with minor updates to match python nuances and style.

This repo was seeded from robot-2026 at commit 7b5e8e0 with tooling and game-independent utilities only. The plan, milestones and design decisions are in `doc/plans/robot-2027-code-plan.md`; swerve background is in `doc/swerve/`.

## Build & Development Commands

**Setup (first time):**
```bash
make                    # Creates venv and installs dependencies (uses Makefile)
# OR manually:
python -m venv venv
pip install --pre -r requirements.txt   # RobotPy 2027 beta, Python 3.15
python -m robotpy sync  # Installs pyproject.toml dependencies to robotpy cache
```

**RobotPy 2027 only:** the repo runs the newest RobotPy 2027 release, now beta 1 (SystemCore, Python 3.15, `requirements.txt`; no roboRIO, 2026 or older-beta support: move to each new release once REV and CTRE have builds for it, and keep no code for the old one). `examples/dashboard-test` runs on the same version and in the same environment, with its own `requirements.txt` added. Linux needs glibc 2.41+ (Debian 13 / `python:3.15-trixie`, not Ubuntu 24.04). 2027 renamed nearly every WPILib method to snake_case, renamed test mode to utility mode, moved `Alert` to `wpiutil`, replaced `SmartDashboard`/`SendableChooser` with `tunables`/`telemetry` (our wrapper is `utils/dashboard.py`), and dropped pyfrc (robot tests are in `wpilib.testing`, isolation is `[tool.robotpy.testing]`, and there is no `robotpy coverage` command; use `python -m coverage run -m robotpy test`). Beta 1 renamed the robot's mode methods (`utility_init`/`utility_exit` became `utility_start`/`utility_end`, and so on); one with an old name is silently never called, so `tests/test_robot_lifecycle.py` checks ours. `robotpy-urcl` and `robotpy-pathplannerlib` have no 2027 builds yet.

**Run simulator:**
```bash
make sim                # Runs coverage tests then launches simulator
python -m robotpy sim   # Direct simulator launch
```

**Run tests:**
```bash
python -m robotpy test              # Run all tests
python -m coverage run -m robotpy test   # Run tests with coverage (used by CI)
```

**Lint:**
```bash
make lint               # ruff check + ruff format --check (same as CI)
make format             # auto-fix lint and format
make typecheck          # pyright (informational for now)
pre-commit install      # once per clone: runs ruff on every commit
```

**Deploy to robot:**
```bash
make deploy             # Deploys libraries and code to the robot. (requires robot connection)
python -m robotpy deploy
```

**Style:**
Code is formatted with `ruff format` and linted with `ruff check`; settings live in `pyproject.toml`. Don't hand-format or argue style in reviews: run `make format`. Add type hints to new code; pyright runs in CI (non-blocking until the existing findings are fixed).

## Architecture

### Entry Point & Robot Lifecycle

`robot.py` defines `MyRobot(commands2.TimedCommandRobot)` running at 50 Hz (20 ms period). It sets up logging (wpilog via `DataLogManager`, Python logging via `utils/datalog_bridge.py`), loop timing (`utils/loop_timing.py`, logged under `/Telemetry/FrameTiming/` at 10 Hz), `RobotHealth` telemetry (`subsystem/health/`), and the swerve `Drivetrain`. `build_drivetrain()` (`subsystem/drivetrain/drivetrain_hardware.py`) builds it from the real IO on the robot and in the simulator alike; on the robot URCL also logs every SparkMax. In test mode, holding A on the driver controller runs whatever is picked on the dashboard's `Characterization` chooser (letting go stops it; B and the left bumper step through the options): `ModuleCheck` (`commands/drive/module_check.py`, every wheel to 0, 90 and 180 degrees on blocks) by default, or a SysId or calibration test.

Keep `robotInit` declarative: one line per part (`self.drivetrain = self.drivetrainInit()`, `self.teleop = bind_driver_controls(...)`, `self.characterization = bind_test_controls(...)`), with the procedure in helper methods or `bind_*` functions in `commands/drive/bindings.py`.

`MyRobot.callAndCatch` wraps calls to catch and log exceptions without crashing the robot on hardware (exceptions are re-raised in simulation so tests fail).

### Swerve design rules (see `doc/plans/robot-2027-code-plan.md`)

- Vendor code (REV, CTRE) only appears in IO implementations named `*_spark.py`, `*_cancoder.py`, `*_onboard.py`; everything else uses the `ModuleIO`, `AbsoluteEncoderIO` and `GyroIO` interfaces, which exist so a different motor controller or sensor means one new implementation file.
- No simulated IO classes: in `robotpy sim` and in tests the robot code builds the real vendor objects, each vendor library simulates its device through the HAL, and the physics model (`sim/`, `physics.py`) moves them.
- Module gearing comes from presets (MK4i L1 to L3, MK4 L1 to L4) that also carry steer inversion and encoder direction; per-robot config holds CAN IDs, offsets and drive inversion, in git.
- One steering angle source per module, SI units everywhere, `ChassisSpeeds.discretize` before kinematics.
- Read each hardware signal once per loop into an inputs dataclass and log that object; publish dashboard-only values at 10 Hz.
- Configure every SparkMax from defaults on each boot; don't rely on controller flash.

### Robot config (`config/`)

`config/module_presets.py` holds the SDS gearing presets (MK4i L1 to L3, MK4 L1 to L4; `MK4I_L2` is the default) with steer and encoder direction. `config/robot_config.py` defines the frozen `CornerConfig` and `RobotConfig` types; each robot is one file in `config/robots/` exporting `CONFIG`, registered in `config/loader.py`. `load_robot_config()` picks the robot from the persistent NT value `/robot/name` (default `swerve_test_bot`). Offsets are in rotations, wrapped to [-0.5, 0.5); log every offset or wheel radius change in `doc/swerve/calibration-log.md`. `tests/drivetrain/test_swerve_config.py` checks every preset and robot config.

### Drivetrain IO (`subsystem/drivetrain/io/`)

`ModuleIO`, `AbsoluteEncoderIO` and `GyroIO` are abstract interfaces, each with an inputs dataclass (`ModuleInputs`, `AbsoluteEncoderInputs`, `GyroInputs`) filled once per loop by `update_inputs()`. There are no simulated implementations (see Simulation below). `utils/inputs_publisher.py` publishes an inputs dataclass to NT (and so to the wpilog) every loop.

Hardware versions: `module_io_spark.py` (two SparkMax + NEO, configured from defaults each boot; REV 2027 has no conversion factors, so the class converts native rotations and RPM to SI itself and scales the closed-loop gains, with steer position wrapping; `SparkSettings` in the robot config holds current limits and gains), `abs_encoder_cancoder.py` (CANcoder magnet offset left at 0, the config offset is added in code), `gyro_io_onboard.py` (SystemCore built-in IMU, yaw unwrapped to a continuous angle) (the only gyro). REV calls go through `_read()` (2027 `Signal` objects). Tests: `tests/drivetrain/test_hardware_io.py` (vendor sims; skipped where a vendor library is missing, CAN IDs 15-17). REV leaves part of a deleted SparkMax's HAL sim device behind (a re-created one with that CAN ID reads nothing), so tests share one SparkMax per CAN ID for the whole run (`tests/drivetrain/sim_harness.py`).

### Drivetrain (`subsystem/drivetrain/`)

- `swerve_math.py`: pure-Python kinematics (inverse, forward least-squares), `discretize`, `desaturate`, `optimize`, `cosine_scale`, `field_to_robot`, `pose_exp`. Uses its own `ChassisSpeeds`/`ModuleTarget` dataclasses so it is the same on RobotPy 2026 and 2027.
- `module.py`: `SwerveModule` seeds the steer encoder from the absolute encoder on the first good reading, re-seeds while disabled if they disagree by more than 2 degrees, and flags `encoder_failed` (dashboard alert, wheel stopped) after `SEED_TIMEOUT_LOOPS`.
- `drivetrain.py`: `Drivetrain(commands2.Subsystem)` reads modules then gyro each loop, keeps a continuous heading (falls back to wheel spin rate if the gyro drops out), runs WPILib's pose estimator and plain odometry, and logs struct-typed poses, module states and chassis speeds under the `Drive` telemetry table (`/Telemetry/Drive/...`).

WPILib math classes that moved or were renamed in 2027 (geometry, kinematics, estimator) are imported from `utils/wpimath_compat.py`; alerts from `utils/alerts.py`. Use `wpilib.RobotState.isDisabled()` (not `DriverStation`), which exists in both versions.

### Simulation (`physics.py`, `sim/`)

The robot code never sees a simulated object. `robot.py` builds the real `SparkMax`, `CANcoder` and OnboardIMU objects in sim too; REV's `SparkMaxSim`, Phoenix 6 `sim_state` and the OnboardIMU HAL sim device sit behind them. `sim/swerve_physics.py` (`SwervePhysics`) gives each SPARK MAX's simulator its motor's speed with `iterate()` and gets back the volts it applies (REV's simulator runs the firmware, with the config gains, on simulated time, and only while the DS is enabled), steps a `MotorPlant` per motor (`sim/motor_plant.py`, kS/kV/kA) in 1 ms substeps, works out the true pose from each wheel's real gearing and radius, and writes the CANcoders, gyro and battery voltage. `CornerSim` adds faults: initial wheel angle, wrong preset, worn wheel, encoder offset error; `gyro_drift_rad_per_s` covers the gyro. Root `physics.py` runs every 2 ms (`PERIOD_S`) through `add_periodic` in `Robot.simulation_start`, as the volts only change between steps, and draws the true pose on the `Field` widget; whole-robot tests read it as `robot.sim_physics`. Drivetrain unit tests use the `sim_drive` fixture (`tests/drivetrain/conftest.py`, `sim_harness.py`): it builds the drivetrain with `build_drivetrain`, pauses simulated time and steps it with the physics, then runs the robot loop, waits in real time for the CANcoder sims to deliver each value, and reuses the same SparkMax objects in every test, reconfiguring and zeroing them like a reboot. Faults the vendor sims can't produce (a CANcoder that never answers or answers late) are tested on `SwerveModule` with recording fakes in `tests/drivetrain/test_module.py`. REV's simulator reports the encoders as late as the real ones, up to one `encoder_period_ms`, so odometry drifts a little while the robot spins and drives; `sim/real_time.py` steps simulated time along with the real clock, as REVLib 2027 beta 1's simulator never runs otherwise (`tests/test_real_time.py` fails once that's fixed: then delete both); and its first `iterate()` returns the volts from before, so the harness lets time pass after zeroing.

### Teleop driving (`commands/drive/`)

`bindings.py` makes `TeleopDrive` the drivetrain's default command and binds the driver actions from the YAML (robot-relative hold, slow toggle, heading re-zero, X-lock hold, D-pad heading snaps, cancel all). `TeleopDrive` takes plain callables for the sticks so tests drive it without a controller; it shapes the translate stick as a vector (`stick_shaping.py`: round deadband, curve, `VectorSlewLimiter`), flips driver directions for the red alliance (`utils/alliance.py`, works on 2026 and 2027), and holds heading with `HeadingLock` when the rotate stick is released. Driver feel lives in `TeleopSettings`. `robot.py` creates the `InputFactory` before any subsystem. Tests: `tests/drivetrain/test_teleop.py` (both alliances, on the simulated robot) and `tests/test_teleop_controller.py` (whole robot with a simulated Xbox controller).

### SysId and calibration (`utils/sysid/`, `commands/drive/characterization.py`, `commands/drive/calibrate_offsets.py`)

`utils/sysid/` is mechanism-agnostic: a `Characterizable` (name, subsystem, `set_voltage`, `read` returning a `Reading` of applied volts, position and velocity, `angular` flag, `SysIdSettings`, `Gravity` (NONE, ELEVATOR or ARM, which adds kG to the fit; an arm's position is radians with 0 = level) and optional `min_position`/`max_position` that end a test before a hard stop, and `max_travel` that ends it after moving that far) is wrapped in `SysIdTests`. Build mechanisms with the per-kind builders in `utils/sysid/mech/` (`flywheel`, `drivetrain` with a required `max_travel_m` and a 4 V step, `rotary`, `arm` and `elevator` with required limits and gentle defaults; limits that look like degrees are refused). `SysIdTests` builds the four `commands2.sysid.SysIdRoutine` tests (each settles at 0 V first; dynamic tests have their own shorter timeout), writes the wpilog only on the real robot (`log_to_wpilog`), and publishes a quick least-squares kS/kV/kA estimate (`fit.py`) under `/Characterization/<name>/estimate/`. Each mechanism's settings are editable on the dashboard under `/Characterization/<name>/settings/` with a `SysId <name> preset` chooser (Config default, Gentle, Slow ramp) (`tunable.py`); tests are `DeferredCommand`s that read them when they start, values reset to the config on boot, and `max_volts` can't be raised past the config. `CharacterizationChooser` puts every option on one dashboard chooser and `bind()` ties it to controller buttons that only work while enabled in test mode: hold `characterization.run_test` (A) to run the picked test, release to stop (WPILib's SysId safety advice; nothing starts on its own when test mode is enabled). Angular mechanisms log rotations to the wpilog (WPILib's `angularPosition` takes turns), so the SysId app's angular kV/kA are per rotation. Swerve registers drive (wheels locked at 0°, averaged over the four modules, 4 V step), a slow-ramp drive kS/kV test (`Drive feedforward (slow)`, 0.1 V/s, `fit_ka=False`), steer (on blocks, unwrapped angles), `WheelRadiusCharacterization` (spin in place at 0.25 rad/s, gyro vs wheel rotation) and `SteerStepTest` (90° steps, settle time and overshoot per corner). `CalibrateOffsets` runs while disabled from the `Characterization/Calibrate offsets` dashboard button and publishes `offsets_rot` text to paste into the robot config. Measured drive and steer kS/kV/kA in the robot config (`drive_feedforward`, `steer_feedforward`) also set the physics model's motor plants. Tests run commands through the real `CommandScheduler` with paused sim timing (`tests/test_sysid.py`, `tests/test_sysid_mech.py`, `tests/drivetrain/test_characterization.py`, `tests/test_test_mode.py`; shared fakes in `tests/sysid_fakes.py`).

### Controller Config (`utils/controller/`) and Input Factory (`utils/input/`)

Shared data model (`utils/controller/model.py`) defines `ActionDefinition`, `ControllerConfig`, and `FullConfig`. Actions use qualified names: `group.name` (e.g. `drivetrain.rotate`). Input types: BUTTON, ANALOG, OUTPUT, BOOLEAN_TRIGGER, VIRTUAL_ANALOG. D-pad directions are treated as buttons. YAML I/O in `config_io.py`. Portable curve math in `utils/math/curves.py`.

`InputFactory` loads a YAML config (`data/inputs/swerve_test_bot.yaml`), creates `wpilib.XboxController` instances, and provides `getButton()`, `getAnalog()`, `getRumbleControl()` and raw variants. Analog shaping pipeline: inversion -> deadband -> curve -> scale -> slew rate limit, applied per axis. Parameters are published to NT under `/inputs/actions/<group>/<action>/` for runtime tuning.

Swerve translation axes are `raw` in the YAML on purpose: per-axis shaping makes a square deadband and bends diagonals, so the teleop drive command shapes the stick vector's length (radial deadband, curve, slew) instead. Rotation uses the normal pipeline.

### raptaboard pages (`raptaboard_robot/`)

`raptaboard_robot/` builds raptaboard tabs and Stream Deck keys from Python (`Page.row`, `Page.deck`, `Page.save` writes a layout file raptaboard opens). It imports nothing else from this repo, so other teams can copy it; keep it that way. Widget types, settings and deck sizes are checked against `catalog.json`, written by `raptaboard-cli widgets --json` (from raptaboard 0.8.0), so mistakes fail in tests. Pages for this robot live with the code they serve: `commands/drive/zeroing_page.py` is the first (`python -m commands.drive.zeroing_page <file>`), and `tests/test_zeroing_page.py` checks its topics exist on the simulated robot; do the same for new pages. A plain tunable's topic is `/Tunables/<name>`; only a `Selectable`'s pick is at `<name>/selected/tune`. `Page.from_file` loads one arranged by hand: raptaboard's right-click a tab → **Copy as page**, pasted into a file. `Page.publish` puts a page on `/Checkout/Pages/<id>` for raptaboard's **Robot pages** checkbox (0.8.0); `robot.py` publishes the zeroing page and `commands/drive/characterization_page.py`, which has the Characterization chooser and how to run a test (a new test goes in its `BLOCKS` or `CARPET`). `Page.withdraw` takes one back, for a test or subsystem that shows its page only while it's picked: `CharacterizationChooser.add(name, command, page=...)` does both, opening the page when that test is picked and keeping it while that test is picked in Utility mode, enabled or not, so its result can still be read after it ends (`commands/drive/wheel_radius_page.py` is the first). `Page.show` opens a page in raptaboard, through the topic Elastic's library picks tabs with; call it once when it's wanted, not every loop. Published pages stay for the program's run, as a topic goes with its publisher.

`menus.py` puts menus, checkboxes and labels at the top of raptaboard's window (`menu_add("Auto", chooser(topic))`, `checkbox`, `info`; `menu_remove`), on `/Checkout/Bar/<id>`. Adding the same one every loop does nothing. Picking or ticking one must never move the robot, so there's no button; use a page for that. A full row (6 in the robot's own, 2 in raptaboard's two) is an error. This robot's own: which commit it has, while disabled (`utils/code_version.py`; `raptaboard_robot/code_version.py` finds it, and `Checkout` puts it in every checklist's JSON as `code` for the reports, beside a list's own optional `version`), and the **Test to run** menu in Utility mode (`CharacterizationChooser.publish`). `examples/dashboard-test/sample_menus.py` has ones to try in the sim.

The same folder has the checkout checklists, in the format raptaboard's `docs/checklists.md` and `schemas/checkout/` describe. `checklists.py` describes a list (`Checklist`: `confirm`, `watch`, `run`, `enter`, `sublist`), `checks.py` how the robot decides a `watch` step (`moved`, `beam_break`, `pressed`, `within`, `seen`; a check is a generator that yields what the operator should do), `open_step.py` the check or motors of the one step that's open (`OpenStep`; no WPILib or NetworkTables), and `checkout.py` (`Checkout`) puts it all on `/Checkout/`. raptaboard keeps the run: which step is next, results, skips, retries, who ran it. So a list goes on while the robot is off. It sends the run on `/Checkout/Run`; when that says a `watch` or `run` step is `open`, the robot does its part and answers on `/Checkout/Step`, with the run's `id` and `turn` so an old answer is never taken for a new one. A sensor's pass or fail and everything about motors is always decided here. When raptaboard closes, its topic goes and the step is closed. A step or a whole list can have a `page`, which `Checkout.add` publishes and the step's **Open page** button shows. A step can have `widgets` (from `widgets.py`), and `beam_break`, `pressed`, `moved` and `within` bring one themselves (`Reading`, published on `/Checkout/Readings/<list>/<step>` while the step is up). Once its check passes, a step waits for the operator to tap Next, so they see that it did; one with `ask` waits too, unless the yes was the last thing needed. Only `seen` passes by itself (`acknowledge` on the step changes either). A `run` step runs a `commands2` command while a person holds a controller button (`controls.py`, `controller_button(0, "face_down")`; `toggle=True` for one press on, one off), only while enabled in Utility mode with no FMS and within its `limit_s`. With an `ask`, it runs on after its check has passed until they let go, so there's time to look; then the question is answered. A step's graphs show 30 s, or 15 s past its `limit_s`, and never less than the limit, and keep 5 minutes to look back through (`_for_a_step`), and raptaboard lets them be paused. `motors.py` does it: while the step is open, also while its question is answered, `Owner` holds the command's subsystems with `CANCEL_INCOMING`, so normal buttons and default commands for them do nothing; `also_own` adds subsystems (the drivetrain, so the sticks don't drive) and `idle` runs between holds (an arm that must be held up). The button goes through the Driver Station, not the dashboard, and the motors stop if raptaboard closes. Every start needs a new press: after a disable, a fail or a cancel the button has to be let go first. `open_step.py` has the rules (`Hands` in, `OpenStep.moving` out) and `tests/test_checklist_motors.py` tests them with the real scheduler. A page can say what the robot's own buttons and sticks do (`Page.hint`): text and a picture only, for bindings made the usual way, with the controller given by number, name or both (`controller="driver", port=0`); it runs and owns nothing. With a number, `PageMotors` reads the button (`controls.in_use`) while the page is open and says so (`pressed`), and raptaboard lights the picture. Keep hints matching the bindings (`tests/test_characterization_page.py` checks ours against the YAML). A page can also have buttons that run motors themselves, for a test with none of its own (`Page.control`, and `Page.idle` for between presses; `page_controls.py`): they count only while raptaboard shows that page, which it says on `/Checkout/OpenPage`, in Utility mode with no FMS, one at a time, and the page owns all their subsystems for as long. `PageMotors` is a `Subsystem`, so the scheduler runs it and `Checkout` isn't needed; it says what's going on on `/Checkout/PageControls`. A checklist's `run` step comes first (`motors.before_a_step`). No list is in `robot.py` yet, as raptaboard has no screen for them until 0.8.0; `examples/dashboard-test/sample_checklists.py` has one for trying the screen in the sim: it reads real `DigitalInput`s and an encoder, set by `SimHands`, or by hand in the sim's window when the chooser `/Tunables/DashTest/PretendHands` is Off (the sim's window opens choosers, not plain booleans), and spins a made-up flywheel with controller 0, as its page "Sample flywheel" does. Tests: `tests/test_checklists.py` and `tests/test_page_controls.py`, with made-up sensors and time. A change to what's published needs the same change in raptaboard's schemas.

### Examples (`examples/`)
Stand-alone example robots, each with its own `robot.py`. The `*-sysid` examples are references for the shared SysId tool planned in `utils/sysid/`.

### CAN ID Convention

Drivetrain modules start at CAN ID 50 with 3 consecutive IDs per module (drive, steer, encoder). Additional mechanisms count backwards from CAN ID 40. CAN IDs 15-19 are reserved for unit tests and must not be used for hardware.

## Key Libraries

- `robotpy` 2027.1.0b1 on Python 3.15 - WPILib Python bindings (SystemCore)
- `robotpy-rev` - REV SparkMax motor controllers
- `phoenix6` - CTRE CANcoder absolute encoders
- `robotpy-pathplannerlib` - Autonomous path planning (no 2027 build yet; not installed)
- `photonlibpy` - PhotonVision camera integration
- `commands2` - WPILib command-based framework
- `robotpy-urcl` - (no 2027 build yet; optional) Unoffical library to enable capture of Rev Robotics CAN control frames.

## CI Pipeline

GitHub Actions (`.github/workflows/robot_ci.yml`):
- Unit tests (RobotPy 2027, Python 3.15) on Linux (in a `python:3.15-trixie` container, with coverage report artifact and sim smoke test), Windows and macOS: `python -m robotpy test`
- Lint and format: `ruff check .` and `ruff format --check .`, rules from `pyproject.toml` (same as `make lint` and pre-commit; blocking)
- Type check: pyright, informational (stays green, reports the error count as a warning)
- pip caching on every job, and a new push cancels the superseded run
- pdoc docs build, deployed to GitHub Pages from `main`
- Dependabot keeps GitHub Actions versions current

## Documentation for students
The code's main readers are students who are fairly new to programming. Code they will read or edit (config, subsystems, commands, utilities) needs:
 - A module docstring that says what the file is for and how to use it, in plain language
 - Docstrings on every public class, function and property with `Args:`, `Returns:` and units (meters, radians, rotations)
 - A short `>>>` example on anything a student calls or edits directly
 - Comments on config values saying where the number came from and how to re-measure it
Docstring examples in `config/` are run by `tests/drivetrain/test_swerve_config.py` (doctest), so keep them correct; add new modules with examples to that test.

## Unit Tests
 - Unit tests should be encouraged and written
 - Unit tests generated by Claude should be commented as such
 - Unit tests should use sim feedback when working with hardware based devices: build the real device objects and drive them from a physics model through the vendor sims, never a fake "sim" class the robot code would see
 - Prefer pytest style (plain classes + `assert`) over `unittest.TestCase` — pyfrc/robotpy uses pytest as its test runner

## NetworkTables

**Each subsystem logs its own state** with the 2027 `telemetry` module (`SmartDashboard` is gone): `table = telemetry.get_table("Drive")`, then `table.log("name", value)` or `table.log_unit("speed", value, "m/s")`. Values go to every registered backend (NetworkTables under `/Telemetry/<table>/...` and the wpilog). Structs and objects with `log_to` (Mechanism2d) log the same way; arrays need `element_type=`. See `subsystem/health/` for the pattern: small blocks, each with one `update()`, each logging to its own table.

**Values a dashboard can change** (setpoints, choosers, buttons) use `tunables` (`tunables.add_double`, `Selectable`, `add_boolean`) or our wrapper `utils/dashboard.py` (`Choice`, `button`). Tunables appear under `/Tunables/`.

**Not yet migrated:** `config/loader.py` and `utils/input/factory.py` still use `ntcore.util.ntproperty`, and some code (drivetrain, sysid, loop timing, `inputs_publisher`) still makes raw NetworkTables publishers. These move to `telemetry` and `tunables` as their subsystems are refactored; don't add new `ntproperty` or raw publishers.


## WPILib Upstream Development

### Repository & Fork

- **Upstream:** `wpilibsuite/allwpilib` — the main WPILib C++/Java/Python library
- **Our fork:** `tuffinmuffin/allwpilib` — cloned to `/Users/nbeasley/FRC/allwpilib`
- **Docs:** WPILib docs are at https://docs.wpilib.org — source code docs are sparse, mostly inline comments
- **Contribution policy:** BSD-3 license, no CLA required. Bug fixes generally accepted. Must pass `wpiformat` and `./gradlew check`.

### Key Directories in allwpilib

- `simulation/halsim_gui/` — Simulation GUI (driver station, joysticks, hardware viz)
- `hal/` — Hardware Abstraction Layer
- `wpigui/` — GLFW-based GUI framework used by halsim_gui
- `wpilib/` — Main WPILib library (Java)
- `wpimath/` — Math utilities
- `cscore/` — Camera support (has Objective-C++ examples for macOS patterns)

### Building & Installing (macOS)

Requires Java 17 (Gradle 8.x does not support Java 25):

```bash
brew install openjdk@17
export JAVA_HOME=/opt/homebrew/opt/openjdk@17
export PATH="/opt/homebrew/opt/openjdk@17/bin:$PATH"

cd /Users/nbeasley/FRC/allwpilib
./gradlew :simulation:halsim_gui:build
```

Built binary: `simulation/halsim_gui/build/libs/halsim_gui/shared/osxuniversal/release/libhalsim_gui.dylib`

**Installing into robotpy venv:**

**The allwpilib branch must match your robotpy version to avoid ABI mismatches.**
Check `pyproject.toml` for the robotpy version (e.g. `2027.1.0b1`) and build from the matching tag.

```bash
# Back up original
cp venv/lib/python3.*/site-packages/halsim_gui/lib/libhalsim_gui.dylib \
   venv/lib/python3.*/site-packages/halsim_gui/lib/libhalsim_gui.dylib.bak

# Install built binary
cp /Users/nbeasley/FRC/allwpilib/simulation/halsim_gui/build/libs/halsim_gui/shared/osxuniversal/release/libhalsim_gui.dylib \
   venv/lib/python3.*/site-packages/halsim_gui/lib/libhalsim_gui.dylib

# Restore original
cp venv/lib/python3.*/site-packages/halsim_gui/lib/libhalsim_gui.dylib.bak \
   venv/lib/python3.*/site-packages/halsim_gui/lib/libhalsim_gui.dylib
```

### Code Style

- C++ formatting: run `wpiformat` (install via `pip install wpiformat`)
- `wpiformat` needs `git remote set-head origin main` if origin/HEAD is not set
- Gradle spotless checks run automatically during build

## Commit messages
 - Leave off Claude coauthor for main files

## Claude.md updates
If Claude sees an area that would benifit for remembering or having instructions in the future Claude should suggest adding it to CLAUDE.md
