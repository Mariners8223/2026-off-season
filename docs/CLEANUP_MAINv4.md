# The MAINv4 cleanup

`MAINv4` was branched from `MAINv3` at commit `caed4e65` ("changes") on 2026-12-04. Everything under `src/` was
gone through:

- Code that nothing used was deleted.
- Classes and files were renamed to PascalCase; methods, fields and locals to camelCase; constants to UPPER_SNAKE.
- Every method got Javadoc.
- Stale comments were removed (the `//fix: CHANGE / REASON / PREVIOUS VERSION` notes and commented-out code).

**Robot behavior did not change** apart from the small dashboard / log differences listed below. Log keys,
dashboard keys, motor log names, `@AutoLog` field names and PathPlanner named-command strings are all identical.

## Getting deleted code back

Everything deleted is still in git. Use the MAINv3 paths listed below:

```bash
git show caed4e65:src/main/java/frc/robot/RobotContainer.java        # print an old file
git checkout caed4e65 -- src/main/java/frc/util/LocalADStarAK.java   # restore a whole file
git log --follow -- src/main/java/frc/robot/subsystems/Shooter/hood/HoodSubsystem.java
```

## File / class renames

Packages (folders) kept their names. The one exception: in git, the shooter files sat under both `shooter/` and
`Shooter/`. They are now all under `Shooter/`, matching the Java package `frc.robot.subsystems.Shooter`.

| MAINv3 | MAINv4 |
| --- | --- |
| `commands/Shooter/flyWheelCommand` | `FlywheelCommand` |
| `commands/Shooter/homeHood` | `HomeHood` |
| `commands/Shooter/kickerOn` | `KickerOn` |
| `commands/Shooter/openHood` | `OpenHood` |
| `subsystems/shooter/flywheel/flyWheelConstants`, `flyWheelIO`, `flyWheelIOReal`, `flyWheelsubsystem`, `flyWheelSysID` | `subsystems/Shooter/flywheel/FlywheelConstants`, `FlywheelIO`, `FlywheelIOReal`, `FlywheelSubsystem`, `FlywheelSysId` |
| `subsystems/shooter/hood/hoodConstants`, `hoodIO`, `hoodIOReal`, `hoodSubsystem` | `subsystems/Shooter/hood/HoodConstants`, `HoodIO`, `HoodIOReal`, `HoodSubsystem` |
| `subsystems/shooter/kicker/kickerConstants`, `kickerIO`, `kickerIOReal`, `kickerSubsystem` | `subsystems/Shooter/kicker/KickerConstants`, `KickerIO`, `KickerIOReal`, `KickerSubsystem` |
| `Intake/rackAndPinion/rackAndPinionConstants`, `rackAndPinionIO`, `rackAndPinionIOReal`, `rackAndPinionSubsystem` | `RackAndPinionConstants`, `RackAndPinionIO`, `RackAndPinionIOReal`, `RackAndPinionSubsystem` |
| `Intake/rackAndPinion/intakeFullExtension`, `intakeFullRetraction`, `slightlyOpenAndCloseIntake` | `IntakeFullExtension`, `IntakeFullRetraction`, `SlightlyOpenAndCloseIntake` |
| `Intake/transfer/transferConstants`, `transferIO`, `transferIOReal`, `transferSubsystem`, `transferOn`, `transferReverse` | `TransferConstants`, `TransferIO`, `TransferIOReal`, `TransferSubsystem`, `TransferOn`, `TransferReverse` |
| `Intake/Rollers/RollerCommands` | `RunRollers` |
| `Intake/Rollers/rollersReverse` | `RollersReverse` |
| `DriveTrain/SwerveModules/SwerveModuleIOSIM` | `SwerveModuleIOSim` |

The `@AutoLog` inputs classes kept their names (`FlywheelInputs`, `HoodIOInputs`, `KickerIOInputs`,
`RackAndPinionInputs`, `RollersInputs`, ...), because those names are part of the log keys.

## Notable member renames

| Where | MAINv3 | MAINv4 |
| --- | --- | --- |
| `RobotContainer` | `flyWheelSysID` | `flywheelSysId` |
| `RobotContainer` | `warmpupshooterAutoBump`, `warmpupshooterAutoTrench` | `warmUpShooterForBump`, `warmUpShooterForTrench` (command names unchanged) |
| `Constants` | `SHOOTING_ANGLE_TOLERANCE` | `SHOOTING_ANGLE_TOLERANCE_DEG` |
| `Constants` | `ConstantShootingRanges` | `ShootingDistances` |
| `Constants.TrenchLocations` | `upRightTrench`, `downRightTrench` (`upLeftTrench`, `downLeftTrench`) | `UP_TRENCH`, `DOWN_TRENCH` (the "left" ones were deleted on 2026-12-05, when red started using the flipped blue ones) |
| `DriveBaseConstants` | `DISTANCE_BETWEEN_WHEELS_HORIZONTAL` / `_VERTICAL` | `WHEELBASE_METERS` / `TRACK_WIDTH_METERS` |
| `VisionConstants` | `maxHeightDeviation`, `maxSingleAmbiguity`, `poseConfidentTimeSec`, ... | `MAX_HEIGHT_DEVIATION_METERS`, `MAX_SINGLE_AMBIGUITY`, `POSE_CONFIDENT_TIME_SECONDS`, ... |
| `VisionConstants.CameraConstants` | `POINTING_OUT_CAMERA`, `XYstdFactor` | `RIGHT_CAMERA`, `xyStdFactor` (camera name string unchanged) |
| `RackAndPinionConstants` | `CYCLE_HALF_SECONDS`, `CYCLE_FULL_SECONDS` | `CYCLE_OPEN_HOLD_SECONDS`, `CYCLE_PULLED_IN_HOLD_SECONDS` |
| `RackAndPinionSubsystem` | `rackAndPinionState()` | `getState()` |
| `DevBotConstants` | `DRIVE_MOTOR_ID`-style instance fields | `driveMotorId`, `steerMotorId`, `absoluteEncoderId`, `driveMotorPid`, ... |
| `MarinersController` | `RUN_HZ`, `motorKs` | `runHz`, `staticFrictionVolts` |
| `DashboardPublisher` | `brownoutBattery` | `brownoutAlert` |
| `AutoSelector` | `mirroredAutoMap`, `checkForPathChoiceUpdate` | `mirroredAutos`, `autoChoiceChanged` |
| `DriveCommand` | `MAX_FREE_WHEEL_SPEED`, `MAX_OMEGA_RAD_PER_SEC` (mutable) | `maxWheelSpeed`, `maxOmegaRadPerSec` |

When the compiler can't find a name from an old branch, look it up here or open the new file: the Javadoc says
what each member is.

## Deleted

Whole files (MAINv3 paths):

- `subsystems/DriveTrain/DriveBaseSYSID.java`, `subsystems/shooter/hood/hoodSysID.java`,
  `subsystems/Shooter/kicker/KickerSysid.java`: SysId routines nothing ran (the flywheel SysId stays).
- `frc/util/LocalADStarAK.java`: AdvantageKit pathfinder, never installed (`Pathfinding.setPathfinder` was not called).
- `frc/util/ContinuousConditionalCommand.java`: never used.
- `src/main/deploy/example.txt`, `commands/.gitkeep`, `subsystems/.gitkeep`: template placeholders.

Inside files (all unused, or only used by other deleted code):

- `RobotContainer`: `pass`, `shootWhileAuto`, `warmpupshooterMin`, `Test`, `toggleHood` / `extendHood` /
  `retractHood` / `ishoodopen`, `fuelIncrementer` / `fuelApproximation`, `isShooting` (only a commented-out trigger
  read it), the trench paths (`upLeftTrenchPath`, `upRightTrenchPath`, `configureTrenchPaths`, `passTrench`;
  the `UpLeft` / `UpRight` path files don't exist), `getTuningCommand`, and all commented-out bindings.
- `Robot`: the `tuningCommand` field and `testExit()`. Test mode now only cancels all commands.
- `Constants`: `epsilonEquals`, `MIN_SHOOTING_DISTANCE`, `DISTANCE_FROM_TRENCH_TO_CLOSE_HOOD`.
- `DashboardPublisher`: the `preWarm?` chooser (`configure()`, `getPreWarm()`) and the `Fuel Approximation` value.
- `FieldGeometry`: `passDistance()`, `getDistanceToNearestTrench()`.
- `ShotReadiness`: `manualReadyToShoot()`, `areBallsGoingIntoShooter()` and their debouncers.
- Subsystems: every `tuningCommand()`, `FlywheelSubsystem.getCurrent()`, `FlywheelConstants.ROBOT_TO_SHOOTER`,
  `A_MAX`, `CURRENT_WHEN_SHOOTING`, hub centers, `getHubCenter`, `getCurrent`; unused `KickerSubsystem` methods;
  `HoodIOReal.setVoltage`; the empty `TransferIO` inputs class.
- `DriveBase`: SysId / calibration / PathPlanner-override / pathfinding methods, `getRotation2d`, `getAngle`,
  `getXAcceleration`, `getYAcceleration`, `getAbsoluteChassisSpeeds`, `getDistanceFromPoint2D`, the 2-argument
  `addVisionMeasurement`; `DriveBaseConstants.THETA_K*`, `DrivePID`, `PathPlanner.PATH_CONSTRAINTS`.
- `SwerveModule` / `SwerveModuleIO`: SysId, voltage and calibration methods, `configDutyCycleEncoder`.
- `MarinersController` and its subclasses: setters and getters nothing called (control-mode / setpoint / goal
  getters, the PID tuning code, `setMotorEncoderPosition`, absolute-encoder support in `MarinersSparkBase`,
  profile constructors, `ControllerMaster.stopLoop`, ...).
- `TunableNumber.markSeen()`.

## Small visible differences

- Dashboard: no `preWarm?` chooser and no `Fuel Approximation` number. If the Elastic layout has widgets for them,
  they'll be empty.
- AdvantageKit: the `preWarm?` chooser input and the `isShooting` start/end command inside `Shoot` / `Manual Shoot`
  are gone from the logs.
- Test mode no longer prints "Tried to schedule a null command".

## Merging other branches into MAINv4

Most files were renamed **and** heavily edited, so git usually sees "deleted + added" instead of a rename.
Merging a branch made from MAINv3 or earlier gives modify/delete conflicts on almost every file. What helps:

1. Try `git merge -X find-renames=25% <branch>` so git pairs more of the renamed files.
2. Or, often easier, re-apply the branch's changes by hand: `git diff caed4e65 <branch> -- src` shows exactly
   what that branch changed, and the tables above map the old names to the new ones.
3. Build (`./gradlew build --offline`) and fix the leftover old names the compiler reports.
