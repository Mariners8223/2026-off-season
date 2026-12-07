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
     waypoints, so edit both.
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
- `VisionConstants.CameraConstants.RIGHT_CAMERA`: the yaw is 0 (forward), but the camera may point backwards
  (then it must be 180°). Compare the two cameras' "Accepted Poses" in AdvantageScope.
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
