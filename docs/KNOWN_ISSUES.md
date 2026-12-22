# Known issues

Open problems in the code. Each one says where to look. Remove an entry once it's fixed.

## Test on the robot (fixed 2026-12-05, not yet tried on the real robot)

These fixes change what the robot does. They compile, and the autos were checked as files, but nobody has run them
on the robot yet.

1. **Autos.**
   - `warm up shooter` is now registered. It was used by two autos and four paths but did nothing.
   - The Rush NZ autos used to stop after their first path: `intake` never ends, and it was in a `parallel` group.
   - The `delay` and `collect nz - shoot - repeat` autos used to cut a path short after 1 s: `eject` has a 1 s
     timeout, and it was in a `race` group.

   Those groups are now `deadline` groups with the path first. Run each auto once and check it finishes.
   - `delay` and `collect nz - shoot - repeat` didn't load at all (fixed 2026-12-07): `eject` was grouped with a path
     whose roller markers also need the rollers. `eject` is now a marker at the start of the copies
     `shoot auto part 1 eject` / `shoot auto part 2 eject`. In `delay`, the path's `start rollers` marker (about
     0.8 s in) now cuts the eject short instead of the 1 s timeout. Both now load in simulation; check on the robot
     that they eject and collect as meant. Path changes in the GUI don't reach the copies except through the linked
     waypoints, so edit both. (The current `collect nz - shoot - repeat` no longer ejects; it intakes on
     `shoot auto part 1 intake`, a copy without the `start rollers` marker, because `intake` already runs the rollers.)
   - **Auto shots and hood homing (fixed 2026-12-07, only checked as code).** A running auto owns every subsystem its
     commands use, and anything scheduled on its own that needs one of them cancels the whole auto. Two things did:
     the homing on enable (it needs the hood; the first enable of a match is auto), and `compShot`'s proxied aim when
     it was used for `shoot to hub` (it needs the drivebase). Homing on enable now skips auto, the first
     `shoot to hub` homes the hood itself (at most `AUTO_HOOD_HOMING_MAX_SECONDS`), and `shoot to hub` is `autoShot`:
     `compShot` with the aim inside the shot. Check on the robot, right after power-on, that an auto runs to the end
     and that the first shot homes the hood.
   - **`collect nz - shoot - repeat` timing (2026-12-07, only checked as code).** With the fixed 2 s spin-up its
     second shot started feeding after 20 s, so it never fed. Now the auto shot feeds once `readyToShoot()` is true
     (at most `COMP_SHOT_SPINUP_SECONDS`), and the hood homes during the first path (`home hood`). Check in the logs
     that both shots feed before 20 s, and that "Shooter/Ready/Flywheel" turns true: with `RPM_TOLERANCE` = 20 it may
     not, and then each shot is back to the full 2 s wait.
2. **Intake while intaking (L1 / the `intake` auto command)** now rocks between 75% and fully open, as
   `SlightlyOpenAndCloseIntake` was meant to. Before, it just stayed open. Tune `INTAKE_WIGGLE_FRACTION` and
   `INTAKE_WIGGLE_HOLD_SECONDS` in `RackAndPinionConstants`. To go back to "just open", set the fraction to 1.
3. **Flywheel after auto**: `warm up shooter` leaves the flywheel spinning until the shot. `Robot.autonomousExit()`
   now stops it, so it doesn't spin back up when teleop is enabled.
4. **PathPlanner drive motor model** is now one Kraken X60 per module. It used to be "two Falcon 500s"; Kraken was
   inferred from the 4.7 m/s top speed. If the robot really has Falcons, use `DCMotor.getFalcon500(1)` in
   `DevBotConstants.MODULE_CONFIG`.

## TODOs that need the robot

- `HoodConstants.MOTOR_ID = 18`: the real CAN ID isn't confirmed.
- **Limelight mount: vision is off until this is done.** The Limelight code (2026-12-22) passes its unit tests but has
  not run with the real camera.
  1. In the Limelight web page: an AprilTag pipeline that solves the robot pose, and the 2026 **welded** field map
     (the one `VisionConstants.FIELD_LAYOUT` uses). The hostname must be plain `limelight`, or change the name in
     `CameraConstants`.
  2. Measure from the robot center on the floor to the lens: forward, **right** and up in meters, plus the angles. Try
     them in the web page first; its 3D view shows whether the camera points the right way.
  3. Put the same six numbers, with the same signs, in `VisionConstants.CameraConstants.LIMELIGHT`, and set
     `LIMELIGHT_MOUNT_MEASURED = true`.
  4. Put the robot on a known spot facing tags, and compare "Vision/limelight/Accepted Poses" in AdvantageScope with
     where it really is. If nothing is accepted, see "Vision/limelight/Rejected Reason".
  5. Check the crop that follows the tags (leave the crop in the web page fully open). Hold a tag near the **top** of the
     image: the crop box in the web page must be around it. Limelight's docs don't say which way is up for the crop. If
     the box goes to the bottom and keeps jumping to the whole image, y is flipped: negate `y` in
     `LimelightCrop.cropAroundTags`. Then compare the poses with `CROP_FOLLOWS_TAGS` true and false; they should match.
- `Constants.ShootingDistances.MANUAL_SHOOTING_DISTANCE = 1.8` is a guess; measure "Distance to Hub" with the
  bumper against the hub.

## PathPlanner files

- `Neutral low Trench low.path` still has **unresolved git merge-conflict markers** (`<<<<<<<` / `>>>>>>>`), left
  over from a July 2026 merge, so it isn't valid JSON. No auto uses it. Keep one side in a text editor, or delete it.
- Paths no auto uses: `Copy of shoot auto part 3`, `Neutral low Trench low`, `shoot auto part 3 new`,
  `shoot auto part 4 new`. Delete them in the PathPlanner GUI if they're not needed.

## Odd names kept on purpose (they are log keys)

`"Intake/Secend Rollers Motor"`, `RackAndPinionInputs.enchoderStalled`, `RackAndPinionInputs.PinionRotation`,
`DriveBase` inputs `XspeedInput` / `YspeedInput`, and the command names `"WarmpupshooterAutoBump"` /
`"WarmpupshooterAutoTrench"`. Renaming them changes the logs and dashboards (see the rule in `CLAUDE.md`).
