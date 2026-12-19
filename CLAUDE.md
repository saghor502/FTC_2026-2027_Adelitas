# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

FTC (FIRST Tech Challenge) robot code for team Adelitas, 2026-2027 season (BIOBUZZ), built on the official FTC SDK 12.0 (`FtcRobotController`). All team code lives in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`. Do not edit `FtcRobotController/` — it is the SDK and gets replaced on SDK updates.

## Build / deploy

- Build: `./gradlew :TeamCode:assembleDebug` (Windows: `gradlew.bat :TeamCode:assembleDebug`)
- Deploy: install the APK onto the Control Hub from Android Studio (or `./gradlew :TeamCode:installDebug` with the hub connected over adb). OpModes then appear on the Driver Station.
- There are no unit tests or linters; verification happens on the robot. Telemetry is mirrored to FTC Dashboard (`com.acmerobotics.dashboard`, `http://192.168.43.1:8080/dash` when connected to the hub).

## Architecture

**Hardware is wrapped in "subsystem" classes in `robot/`; OpModes never call `hardwareMap.get()` for hardware a subsystem owns.** Each class states its ownership rule in its header. Subsystems take `(HardwareMap, Telemetry, ...)` in their constructor and are created once in `init()`.

- `Chassis` — sole owner of the 4 mecanum drive motors (`lf`, `rf`, `lb`, `rb`). `mecanumDrive()` (robot-centric) and `fieldCentricDrive(..., headingRadians, powerCap)`. Chassis does **not** own the IMU; field-centric heading is passed in. Also enables bulk caching on all hubs.
- `ImuTurning` — sole owner of the Control Hub IMU (`"imu"`). Hub mounting for this robot: **logo LEFT, USB UP** (`RevHubOrientationOnRobot`). Provides PID point turns (`startTurn` + `update()` loop) and `getHeading()` / `getHeadingRadians()` / `resetYaw()`. Anything needing heading (Odometry, field-centric TeleOp) reads it through this class.
- `Odometry` — dead-wheel pose tracking + BFS path planning on a 2" grid; depends on `Chassis` and `ImuTurning`.
- `Robot` — scoring mechanisms: `launcher` (via `PIDVelocityMotor`), `intake` (DcMotor), `stopper` (positional **Servo**, not CR). Shot state machine `IDLE → SPIN_UP → LAUNCHING`: once the launcher is within `LAUNCHER_MIN_VELOCITY_PERCENT` of target, the stopper opens for `STOPPER_OPEN_TIME_SECONDS`. **`robot.launch(...)` must be called every loop** — it also drives the launcher's ramp and live PIDF updates.
- `PIDVelocityMotor` — wraps a `DcMotorEx` using the hub's built-in velocity PIDF (`RUN_USING_ENCODER`, units are encoder **ticks/sec**, not RPM). Speeding up is immediate; slowing down ramps the target at `maxDeceleration` (avoids violent braking); target 0 switches to `RUN_WITHOUT_ENCODER` and coasts. Requires `update()` every loop.
- `HuskyLensCamera` / `AprilTagAligner` — HuskyLens (I2C `"huskylens"`) AprilTag detection and camera-assisted alignment (last season's code, comments partly in Spanish).

**Tuning via `@Config`:** `public static` fields in `@Config` classes (e.g. `Robot` launcher speeds, PIDF gains, stopper positions, deceleration) are live-editable from FTC Dashboard. `PIDVelocityMotor.setPIDF` only pushes to the hub when values change, so it is safe to call every loop.

**Folders:**
- `teleops/` — competition TeleOps. `NorthBotsSimpleTeleop` (robot-centric) and `NorthBotsFieldCentricTeleop` share the same control scheme and should be kept in sync: gamepad 1 = chassis + launcher speed (Y spin up, B stop, D-pad up/down FAR/NEAR); gamepad 2 = mechanisms (triggers intake, RB shoot, LB manual stopper).
- `autonomous/` — reserved for real competition autonomous OpModes only (see its README).
- `dev/examples/`, `dev/tuning/` — demos and tuning/diagnostic OpModes (e.g. `MotorDiagnostic` lists every configured motor with hub/port and runs it raw).

## Conventions

- Hardware names in code must match the Driver Hub robot configuration (`launcher`, `intake`, `stopper`, `lf`/`rf`/`lb`/`rb`, `imu`, `huskylens`). Each subsystem lists its names in a top-of-class comment.
- The team prefers minimal documentation: short one-line class comments and only comments that add information — no long header blocks.
- OpModes are iterative `OpMode` (`init`/`loop`/`stop`); TeleOps wrap telemetry with `MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry())`.
