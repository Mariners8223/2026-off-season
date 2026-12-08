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

## Test on the robot: power changes (2026-12-07, `powerOptimised`)

1. **Hood rests closed.** With a closed target, once the hood has settled near closed (below
   `CLOSED_REST_BAND_HOOD_ROTATIONS`, slower than `CLOSED_REST_MAX_VELOCITY`, for `CLOSED_REST_SETTLE_SECONDS`) the
   motor is stopped and brakes, instead of the PID pushing about 0.3 V into the hard stop (15-20 A stator, all heat,
   for the rest of the match). If the hood is pushed more than `AT_ANGLE_TOLERANCE_HOOD_ROTATIONS` open, the PID takes
   over again. Check in the logs that `Shooter/Hood/RestingClosed` turns true after a close, that the hood stator
   current then drops to about 0, and that `Shooter/Hood/HoodOpen` doesn't creep up while feeding a closed-hood shot.
   To turn it off, set `CLOSED_REST_BAND_HOOD_ROTATIONS` to 0.
2. **TalonFX current-limit check.** `MarinersTalonFX.setCurrentLimits` now reads the limits back and reports a
   mismatch, and a Talon whose supply current stays above 1.25 x its supply limit for 0.5 s shows an alert once. Expect
   the alert on the Back_Left drive Talon until it is fixed (see Power use below).

## Power use (2026-12-07 match log `akit_26-12-07_16-01-30_isios_q35`)

Where the current went (PDH, mean over the match, about 100 A in all): the four drive motors about 75% (18-20 A each;
the driver is at full stick most of the time, so that is real work), the intake rollers about 10 A, the rest small.
These need someone at the robot; the code can't fix them:

- **Back_Left drive Talon (CAN 7) doesn't limit its current.** Its supply current stayed above 50 A for up to 3 s at
  a time (33.6 s in the match; the other modules at most 0.11 s), its stator current was above 65 A 25% of the time
  (50% in q15), and it got to 82 °C (the others 57-60 °C). That matches the factory limits (70 A supply / 120 A
  stator), not the 40 / 60 A in `DevBotConstants`. No config error was printed at boot. In Tuner X check its current
  limits, its firmware, and that no other device also has CAN ID 7. The new alert (above) reports it.
- **Flywheel follower (CAN 20) draws about 0 A** while spinning near free speed at the same voltage as the lead, so it
  looks mechanically disconnected (belt, coupler or set screw): the lead does all the work. Check the coupling.
- **Intake roller 1 (CAN 14) draws 18-20 A at 100% with nothing in it**: friction. Roller 2 dropped from about 15 A
  to about 4 A at 900 s, so roller 1 is probably binding the same way. Check bearings and alignment. Roller 1's stator
  current was above 60 A 5.8% of the time (13 unjams).
- **Battery** was 12.29 V at rest before the match (not fully charged; about 12.8 V or more is) and fell to 6.88 V,
  just above the 6.75 V brownout. Measured resistance about 18.6 mΩ. Use fully charged batteries and check them with
  a battery tester.
- **CAN bus** was at 87% on average and 100% at peak, with TxFailed motor-output errors at 917, 986 and 990 s and the
  bus-off count rising to 77. Lower the status-frame rates of signals nothing reads, or move devices to a CANivore.
- **Hood `atAngle()` is never true for a closed-hood shot**: the hood rests at 0.006-0.02 hood rotations, above the
  0.005 tolerance, so `readyToShoot()` stays false and `autoShot` always waits the full `COMP_SHOT_SPINUP_SECONDS`
  when the shot table gives a closed hood. Not changed: widening the tolerance changes when shots feed.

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
