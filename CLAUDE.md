# BASE: FRC robot code (2026 REBUILT season)

Java 17, WPILib 2026 (GradleRIO 2026.2.1), command-based, AdvantageKit logging, PathPlanner autos,
PhotonVision, CTRE Phoenix 6 (TalonFX / CANcoder / Pigeon2) and REVLib (Spark Flex), all wrapped by the
team's own `frc.util.MarinersController` motor library.

More detail lives in `docs/`:

| File | What's in it |
| --- | --- |
| `docs/ARCHITECTURE.md` | Every subsystem: motors, CAN IDs, log keys, how a loop runs, the motor library |
| `docs/CONTROLS.md` | Controller bindings and the PathPlanner named commands |
| `docs/KNOWN_ISSUES.md` | Bugs found during the MAINv4 cleanup but **not** fixed, open TODOs, stale auto files |
| `docs/CLEANUP_MAINv4.md` | What MAINv4 renamed / deleted vs MAINv3, how to bring a deleted feature back, merge notes |

## Build, test, run

There is no `java` on PATH; use the JDK that WPILib installs. `python` on PATH is only the Microsoft Store stub,
so don't rely on Python in scripts.

```bash
# Git Bash
export JAVA_HOME="C:/Users/Public/wpilib/2026/jdk"
./gradlew build --offline      # compile + unit tests (~10 s once dependencies are cached)
./gradlew test --offline       # unit tests only (src/test)
./gradlew simulateJava         # desktop simulation (publishes to NetworkTables for AdvantageScope)
./gradlew deploy               # to the roboRIO
```

```powershell
$env:JAVA_HOME = "C:\Users\Public\wpilib\2026\jdk"; .\gradlew build --offline
```

`Constants.ROBOT_TYPE = REPLAY` switches the simulation into AdvantageKit log replay.

## Source layout

```
src/main/java/frc/
  robot/
    Main.java, Robot.java          LoggedRobot: logging setup, mode hooks, the "Field" widget
    RobotContainer.java            subsystems (all static), premade commands, named commands, bindings
    Constants.java                 robot-wide constants (field positions, fixed shooting distances)
    commands/Drive/                DriveCommand (teleop default), AimDriving, MinorAdjust (D-pad)
    commands/Shooter/              FlywheelCommand, OpenHood, KickerOn, HomeHood
    subsystems/DriveTrain/         DriveBase (swerve + pose estimator) and SwerveModules/
    subsystems/Intake/             rackAndPinion/ (intake slide), Rollers/, transfer/ (transfer + funnel)
    subsystems/Shooter/            flywheel/, hood/, kicker/
    subsystems/Vision/             PhotonVision camera (on: VisionConstants.VISION_ENABLED)
    util/                          AutoSelector, DashboardPublisher, FieldGeometry, ShotReadiness, SysIdBindings
  util/
    MarinersController/            the motor library (TalonFX, Spark, sim motor, ControllerMaster)
    FastGyros/                     GyroIO, PigeonIO, SimGyroIO
    Elastic.java, HubTracker.java, PIDFGains.java, TunableNumber.java
src/test/java/frc/util/MarinersController/   unit tests
src/main/deploy/pathplanner/                 autos and paths
src/main/deploy/ElasticLayout.json   dashboard layout (served on port 5800)
```

Some intake commands live next to their subsystem (`subsystems/Intake/*/`) rather than in `commands/`.
Folder (package) names are mixed case on purpose: renaming a folder on Windows breaks other branches' merges.

## Rules for editing this code

1. **Never change a log or dashboard key** unless you mean to. These are read by the Elastic layout,
   `AdvantageScope Layout.json`, old log files and the PathPlanner `.auto` files:
   - `Logger.recordOutput` / `Logger.processInputs` keys,
   - the **field names and class names** of `@AutoLog` input classes (AdvantageKit logs every field under its name;
     the generated class is `<ClassName>AutoLogged`),
   - the first constructor argument of every `Mariners*` motor (logged under `Motors/<name>`),
   - `SmartDashboard.put*`, `LoggedNetworkNumber`, `LoggedDashboardChooser` and `TunableNumber` keys,
   - `NamedCommands.registerCommand` strings, and `.withName(...)` strings (they show in the scheduler log).
   Some keys look like typos (`"Intake/Secend Rollers Motor"`, `enchoderStalled`, `PinionRotation`,
   `"WarmpupshooterAutoBump"`). Leave them as they are.
2. **Naming**: classes and files in PascalCase; methods, fields and locals in camelCase; `static final`
   constants and enum values in UPPER_SNAKE_CASE (mutable static objects such as a `Debouncer` or `Field2d` stay
   camelCase). Put the unit in the name when it isn't obvious (`_METERS`, `Deg`, `Rps`, `Seconds`).
3. **Every method gets Javadoc** that says exactly what it does, with `@param` / `@return`. An `@Override` of an
   IO interface inherits the interface's Javadoc. Command lifecycle methods and `periodic()` get a short
   one-liner saying what this class does there.
4. **Comments** explain *why*, or a non-obvious unit or side effect. Don't leave commented-out code; git keeps the
   history (see `docs/CLEANUP_MAINv4.md` for how to get it back).
5. **Hardware goes through the IO layer**: `XSubsystem` → `XIO` interface (with an `@AutoLog` inputs class) →
   `XIOReal` (and `XIOSim` / Replay where there is one). Subsystems call `io.update(inputs)` then
   `Logger.processInputs(...)` first thing in `periodic()`.
6. Wrap motors in `MarinersTalonFX` / `MarinersSparkBase` / `MarinersSimMotor`, not raw vendor classes. Readings
   are already divided by the gear ratio you give it (mechanism rotations / rotations per second). See
   `docs/ARCHITECTURE.md` → "Motor library".
7. Run `./gradlew build --offline` before committing. The tests in `src/test` cover `MarinersTalonFX` peak-output
   handling.

## Things that surprise people

- `RobotContainer` keeps everything in `public static` fields; commands and utilities reach subsystems through it
  (`RobotContainer.driveBase`, `RobotContainer.xLockWhileShooting`, ...).
- **Circle** is bound three times: `feed` (Manual Shot Feed), the X-lock `RunCommand`, and the flywheel SysId when
  `SysIdBindings.ENABLED` is true. Binding order in the constructor matters. In the comp layout
  (`configureCompBindings()`) circle instead toggles `aimAtHubMode`: a trigger re-schedules `aimAtHub` whenever the
  drivebase is back on its default command, so an R1 aim or a D-pad move doesn't turn the mode off.
- **Comp shots don't own the rollers.** `compFeed()` uses `RunRollers.whenFree`, which only drives the rollers while
  no command owns them, so the L1 intake and a shot can run together. A command group owns every subsystem it uses
  from the moment it starts, so "the shot owns the transfer" doesn't mean it is feeding; `xLockWhileShooting` does.
- The hood homing that runs on enable is kept in `RobotContainer.hoodHoming`; the comp shot buttons wait for it.
  It doesn't run in auto: a running auto owns every subsystem its commands use, so anything scheduled on its own
  that needs one of them (homing, a proxied aim like `compShot`'s) cancels the whole auto. The first auto shot homes
  the hood itself.
- **The shooter is on the robot's back.** Every aim angle in `FieldGeometry` (`shooterAngleToHub`,
  `getShootingAngle`, `shooterAngleToAllianceZone`) points the back at the target, not the front.
- `ShotReadiness.readyToShoot()` is called by the dashboard every loop **and** by the R1 trigger,
  `shootWhenReady` and the auto shot (`autoShot`). They all share one 0.1 s debouncer.
- `VisionConstants.VISION_ENABLED = true` (one camera). Turning it off changes shooting: the pose then comes only from
  odometry, `FieldGeometry.distanceFromHub()` returns `MANUAL_SHOOTING_DISTANCE`, and shoot doesn't aim
  (`aimWhileShooting()` is `Commands.none()`).
- `DriveCommand.slowSpeed()` / `fullSpeed()` change **static** top speeds. The "intake" command uses them, and
  every new `DriveCommand` resets them to full speed.
- **PathPlanner groups**: a named command that never ends (`intake`, `warm up shooter bump`, anything without a
  timeout) must go in a `deadline` group with the path first, never in `parallel` (it would never end). A `race`
  ends when its first command ends, so racing a path against a short command cuts the path. `docs/CONTROLS.md`
  says which named commands end by themselves.
- **In teleop an open intake never sits still.** While the slide was last sent out and no command uses it or the
  rollers, `configureIntakeAgitate()` schedules `agitateIntake` (slide rocks a little, rollers forward). It owns both,
  so a comp shot's `RunRollers.whenFree` feed leaves the rollers to it. A new command that should run with the intake
  out has to require the slide or the rollers, or it will run alongside the agitating.
- **In teleop the flywheel doesn't stop between shots.** Its default command (teleop only) holds
  `RobotContainer.FLYWHEEL_IDLE_RPM`, coasting down to it after a shot. `atSpeed()` is false while idling, so the idle
  speed never counts as "ready to shoot".
- **A closed hood is not under PID.** Once the hood has settled near closed with a closed target, `HoodSubsystem`
  stops the motor (it brakes) and ignores further `openToPercent(0)` calls; it goes back to the PID if pushed open or
  sent anywhere else (`Shooter/Hood/RestingClosed`). This saves the current it used to push into the hard stop.
- `warm up shooter` sets the flywheel speed and ends right away; the flywheel keeps spinning until a shot's
  `FlywheelCommand` ends, and `Robot.autonomousExit()` stops it.
- Test mode only cancels all commands. The old tuning command was removed; tune through `TunableNumber`s
  in AdvantageScope instead.
- Windows + Git Bash: very long heredoc commands are refused. Write the file with the editor tool instead.
  `core.autocrlf=true`, so "LF will be replaced by CRLF" warnings are expected.
