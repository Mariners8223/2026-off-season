# Architecture

## One robot loop (20 ms)

1. `Robot.robotPeriodic()` runs the `CommandScheduler`. That calls every subsystem's `periodic()`, then the
   triggers and commands. Each subsystem first does `io.update(inputs)` + `Logger.processInputs(...)`.
2. `ControllerMaster` is a subsystem too: its `periodic()` logs every motor under `Motors/<motor name>`. The motors' control loops don't run
   here: each motor runs `runController()` on its own `Notifier` thread at 50 Hz.
3. `DashboardPublisher.pollAlerts()` and `update()` publish the dashboard values (and call
   `ShotReadiness.readyToShoot()`, which logs `Shooter/Ready/*`).

Logging is AdvantageKit: real robot → `.wpilog` file + NetworkTables; simulation → NetworkTables;
`Constants.ROBOT_TYPE = REPLAY` → replay a log file and write `<log>_sim.wpilog`.

## Subsystems

| Subsystem | Hardware (CAN ID) | Inputs log key | Notes |
| --- | --- | --- | --- |
| `DriveBase` | 4 swerve modules + Pigeon2 (13) | `SwerveModule/<name>`, `Gyro` | Pose estimator, odometry-trust checks, PathPlanner `AutoBuilder` target. Outputs under `DriveBase/*` |
| `SwerveModule` (×4) | TalonFX drive / TalonFX steer / CANcoder: FL 4/5/6, FR 1/2/3, BL 7/8/9, BR 10/11/12 | `SwerveModule/<name>` | `SwerveModuleIODevBot` (real) / `SwerveModuleIOSim` (sim) / `SwerveModuleIOReplay`. Gains in `DevBotConstants` |
| `Vision` | PhotonVision "Back Camera" (the only camera) | `Camera/<name>` | **On** (`VISION_ENABLED = true`). Multi-tag first, then heading-aided single-tag. Outputs under `Vision/*` |
| `RackAndPinionSubsystem` | TalonFX 16 | `Intake/RackAndPinion` | Intake slide. 0 = in, negative = out (`FULL_TRAVEL_ROTATIONS = -34`). Stall → stops and refuses moves until `clearStall()` |
| `Rollers` | TalonFX 14, 15 | `Intake/Rollers` | Intake rollers, duty cycle. Stall detection (`isStalled()`) is used by `RunRollers` to unjam |
| `TransferSubsystem` | Spark Flex 23 (transfer) + TalonFX 17 (funnel) | (none) | Duty cycle only |
| `FlywheelSubsystem` | TalonFX 19 (lead), 20 (follower) | `Shooter/Flywheel` | Velocity PID + `SimpleMotorFeedforward`. RPM from `FlywheelConstants.SHOT_TABLE` by distance. `holdIdleSpeed(rpm)` holds `RobotContainer.FLYWHEEL_IDLE_RPM` between teleop shots (default command) |
| `HoodSubsystem` | TalonFX 18 (**ID not confirmed**) | `Shooter/Hood` | Position PID, 0 to `MAX_OPEN_HOOD_ROTATIONS`. Must home first (`HomeHood`). With a closed target, once it has settled near closed the motor is stopped (brakes) instead of pushing into the hard stop; `Shooter/Hood/RestingClosed` (see `HoodConstants.CLOSED_REST_*`) |
| `KickerSubsystem` | Spark Flex 21 (lead), 22 (follower) | `Shooter/Kicker` | Fixed duty cycle (`KickerConstants.DUTY_CYCLE`) |

Every subsystem follows the IO pattern: `XSubsystem` → `XIO` (interface + `@AutoLog` inputs class) → `XIOReal`.
Only the drivetrain and the gyro have simulation IO. The mechanisms create their `XIOReal` in simulation too (vendor sim, no physics).

## Shooting flow

- `FieldGeometry.distanceFromHub()` → `FlywheelConstants.getRPM(distance)` and `getHoodPercent(distance)`
  (interpolated from `SHOT_TABLE`).
- `FieldGeometry.getShootingAngle()`: at the hub inside the alliance zone, otherwise halfway between the hub and the
  nearest trench.
- `ShotReadiness.readyToShoot()`: aimed within `SHOOTING_ANGLE_TOLERANCE_DEG` (skipped with vision off), pose
  confident (always true in auto), hood `atAngle()`, flywheel `atSpeed()` (never true at the idle speed), all held
  for 0.1 s.
- `RunRollers.whenFree(rollers)`: a roller command that doesn't claim the rollers and only drives them while no other
  command owns them (the comp feed, so it doesn't cancel the L1 intake). `RunRollers` sends its output every loop.
- `feed` = transfer + kicker + rollers. `cycleIntakeWhileShooting` moves the intake slide out and part way in over
  and over, pushing balls toward the transfer.
- `agitateIntake` (teleop, started by `configureIntakeAgitate()`): while the intake is out and nothing else uses the
  slide or the rollers, the slide rocks a little (`SlightlyOpenAndCloseIntake` with `AGITATE_FRACTION` /
  `AGITATE_HOLD_SECONDS`) and the rollers run forward. The intake toggle's extend ends once the slide is open
  (`isOpen()`) so it can start.

## Pose and vision

- `DriveBase` uses a `SwerveDrivePoseEstimator`. The gyro itself is never reset: `reset(pose)` / PS-button
  `resetOnlyDirection()` move the estimator instead, so always use `getHeading()` (field heading), not the raw gyro.
- Odometry trust (`DriveBaseConstants.OdometryTrust`): a collision (acceleration spike) or skid (wheel speeds
  disagree) marks odometry untrusted. For `ODOMETRY_UNTRUSTED_TIME_SECONDS` after that, vision is trusted more
  and the pose isn't "confident".
- `Vision.isPoseConfident()`: a good multi-tag frame in the last `POSE_CONFIDENT_TIME_SECONDS` with no collision
  after it (always true with vision off).

## Motor library (`frc.util.MarinersController`)

- `MarinersTalonFX`, `MarinersSparkBase` (Spark Max / Flex) and `MarinersSimMotor` extend `MarinersController`.
- **Units**: every position / velocity is the motor reading **divided by the gear ratio** (`MarinersMeasurements`),
  so mechanism rotations and rotations per second. Pass the gear ratio in the constructor, or set
  `setMeasurements(...)`. Sparks report velocity in RPM; `MarinersSparkBase` divides it by 60 for the readings, but
  a MOTOR-mode velocity setpoint on a Spark is still in RPM (no Spark uses one today).
- A Spark config error (REVLib throws on everything but a timeout) is caught and reported as a motor error, so a
  missing or misconfigured Spark doesn't stop the robot code from starting.
- TalonFX current limits: `setCurrentLimits` reads the limits back from the Talon (up to 3 tries) and reports an
  error if they don't match. While running, a Talon whose supply current stays above 1.25 x its supply limit for
  0.5 s is reported once ("...the Talon isn't limiting"): its limit isn't working (see `docs/KNOWN_ISSUES.md`,
  Power use).
- **ControllerLocation.RIO**: the PID + feedforward + static friction are calculated on the roboRIO and sent as
  volts. **MOTOR**: the setpoint and feedforward are sent to the controller's own PID (less CAN traffic).
- `setReference(value, mode)` / `setReference(value, mode, feedForward)`; profiled modes run a WPILib
  `TrapezoidProfile` (`setProfile(constraints)`).
- `setMotorAsFollower(leader, inverted)`, `setCurrentLimits(...)`, `enableSoftLimits(...)`,
  `enablePositionWrapping(...)`, `setPIDF(gains)`, `setStaticFeedForward(volts)`.
- `ControllerMaster` is a singleton created by the first motor: it starts each motor's Notifier, logs every
  motor each loop, and shows queued motor errors as dashboard alerts.
- **Controller rate**: every motor's Notifier runs at `ControllerMaster.ON_RIO_CONTROLLER_HZ` /
  `MOTOR_CONTROLLER_HZ` (by its `ControllerLocation`). `motor.setRunHz(hz)` right after creating a motor gives it
  its own rate: it restarts the Notifier and moves the TalonFX position / velocity / acceleration signals (or the
  Spark control frame) to the same rate. `getRunHz()` reads it. The TalonFX logging signals (current, voltage,
  temperature, duty cycle) keep their own fixed rates; change one with `getMotor().getX().setUpdateFrequency(...)`
  the way `HoodIOReal` does for the stator current.
- `reportError` / `reportWarning` print to the Driver Station and queue a dashboard alert (shown from the main
  loop, because they are often called from a Notifier thread). An alert stays on until the code restarts.

## Utilities

| Class | What it does |
| --- | --- |
| `robot.util.AutoSelector` | Loads every PathPlanner auto (and a mirrored copy), the `chooser` / `sideChooser` dashboard choosers, path preview |
| `robot.util.DashboardPublisher` | Values published every loop, controller / brownout alerts, manual-shot settings |
| `robot.util.FieldGeometry` | Hub / trench / alliance-zone math relative to the robot |
| `robot.util.ShotReadiness` | `readyToShoot()` |
| `robot.util.SysIdBindings` | Flywheel SysId on circle when `ENABLED` |
| `util.TunableNumber` | A number editable from the dashboard (`/Tuning/<key>`), with `hasChanged()` |
| `util.PIDFGains` | PID + feedforward gains bundle used by the motor library |
| `util.HubTracker` | 2026 hub-active shifts, from the FMS game-specific message and the match time |
| `util.Elastic` | Elastic dashboard notifications and tab selection |
| `util.FastGyros` | `GyroIO` with `PigeonIO` (real) and `SimGyroIO` (integrates the swerve module deltas) |
