# Known issues

Found during the MAINv4 cleanup (2026-12-04). That cleanup did not change behavior, so **none of these are fixed**.
Each one says where to look. Remove an entry once it's fixed.

## Probably bugs

1. **Autos call a named command that doesn't exist: `warm up shooter`.** It is used in the autos `New Rush NZ With
   Trench Return` and `Rush NZ Auto With Shooting`, and in
   event markers of `depot part 1`, `mid nz to bump low`, `part 3 - nz clenup` and `shoot auto part 3`.
   Only `warm up shooter bump` and `warm up shooter trench` are registered (`RobotContainer.configureNamedCommands`),
   so PathPlanner runs nothing there and the flywheel isn't spun up early. Fix: rename it in the PathPlanner GUI,
   or register `warm up shooter`.
2. **`SlightlyOpenAndCloseIntake` doesn't move back and forth.** `initialize()` sends 75% open and then the open
   position in the same loop, so only the second move happens. It also never ends, so `.repeatedly()` in
   `RobotContainer.intakeWithSlowDrive` does nothing.
3. **On red, `FieldGeometry.nearestTrench()` uses blue-side trenches.** The hub is flipped for red, but the trench
   poses are not (red uses `UP_LEFT_TRENCH` / `DOWN_LEFT_TRENCH` at x ≈ 3.6 m). Outside the alliance zone the
   shooting angle is "halfway between the hub and the nearest trench", so on red it aims at the wrong spot.
   This only matters with vision on.
4. **`OpenHood.end()` leaves a wrong hood target.** `HoodSubsystem.open(0, true)` closes the hood but sets
   `targetPosition` to the hood position for distance 0. After a shot, `atAngle()` and the
   `Shooter/Hood/TargetPosition` log disagree with where the hood really is, until the next open.
5. **`DriveBase.drive()` / `drivePP()` call `Logger.processInputs("DriveBase", ...)` again**, on top of
   `periodic()`, so the DriveBase inputs are processed twice in a loop.
6. **`FlywheelInputs.distanceToHub` is never set**, so it is always 0 in the logs.
7. **`MarinersSparkBase` in MOTOR velocity mode sends rotations per second**, but the Spark's own velocity PID
   expects RPM. Nothing uses it today (the kicker runs on duty cycle; `KickerSubsystem.stop()` sends velocity 0,
   which is 0 in either unit).
8. **`MarinersController.reportError` / `reportWarning` close their dashboard `Alert` right away**
   (try-with-resources), so the alert never shows. The Driver Station message still prints.
9. **PathPlanner robot config vs simulation motor**: `DevBotConstants.MODULE_CONFIG` uses `DCMotor.getFalcon500`,
   while `SwerveModuleIOSim` simulates a Kraken X60. Check which motor the robot really has.

## TODOs in the code

- `HoodConstants.MOTOR_ID = 18`: the real CAN ID isn't confirmed.
- `VisionConstants.CameraConstants.RIGHT_CAMERA`: the yaw is 0 (forward), but the camera may point backwards
  (then it must be 180°). Compare the two cameras' "Accepted Poses" in AdvantageScope.
- `Constants.ShootingDistances.MANUAL_SHOOTING_DISTANCE = 1.8` is a guess; measure "Distance to Hub" with the
  bumper against the hub.

## Odd names kept on purpose (they are log keys)

`"Intake/Secend Rollers Motor"`, `RackAndPinionInputs.enchoderStalled`, `RackAndPinionInputs.PinionRotation`,
`DriveBase` inputs `XspeedInput` / `YspeedInput`, and the command names `"WarmpupshooterAutoBump"` /
`"WarmpupshooterAutoTrench"`. Renaming them changes the logs and dashboards (see the rule in `CLAUDE.md`).

## PathPlanner files no auto uses

Paths: `Copy of shoot auto part 3`, `Neutral low Trench low`, `shoot auto part 3 new`, `shoot auto part 4 new`.
They're left in `src/main/deploy/pathplanner/paths/`. Delete them in the PathPlanner GUI if they're not needed.

## Outside `src/`

- `tools/` is committed to git with a whole Python virtual environment (`tools/.venv`, about 4,900 files).
  It probably belongs in `.gitignore`.
- `Robot` logs `ProjectName = "MyProject"` (the WPILib template value).
