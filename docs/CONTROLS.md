# Controls

One PS5 controller on port 0 (`RobotContainer.driveController`). All bindings are in
`RobotContainer.configureMechanismBindings()` and `configureDriveBindings()`.

## Driving (teleop)

| Input | What it does |
| --- | --- |
| Left stick | Drive, field-relative (flipped 180° on red) |
| Right stick X | Turn |
| R2 (analog) | Slow down: full speed released, down to 50% pressed (10% while aiming in `AimDriving`) |
| PS | Reset the field heading (`DriveBase.resetOnlyDirection()`) |
| Circle (hold) | Wheels in an X **and** feed (see below) |
| D-pad (8 directions) | `MinorAdjust`: drive 0.3 m/s per axis in that field direction |

`DriveCommand` is set as the drivebase default command while teleop is enabled.
While a shot is feeding (`xLockWhileShooting`) and the sticks are still, the wheels hold an X.
While the "intake" command runs, the top speed drops to 63% (`DriveCommand.slowSpeed()`).

## Mechanisms

| Input | What it does |
| --- | --- |
| L1 (hold) | Intake: rollers forward (they unjam themselves on a stall), intake slide rocks between 75% and fully open (`SlightlyOpenAndCloseIntake`), drive slower. Released: the slide stays open |
| R1 (hold) | Shoot: flywheel + hood for the distance to the hub, aim (vision on only). Once `readyToShoot`: feed (transfer + kicker + rollers) and cycle the intake |
| Cross (hold) | Manual shot: flywheel RPM and hood from the dashboard ("Manual Flywheel RPM", "Manual Hood Percent"). Intake cycling starts after 2 s held. No aiming, no pose check |
| Circle (hold) | Feed ("Manual Shot Feed"), used with cross. Also X-locks the wheels |
| Triangle (hold) | Outtake: intake out (if it isn't), rollers backwards, transfer backwards outside the alliance zone |
| Square (press) | While cycling: stop cycling and pull the intake in. Otherwise: toggle the intake in/out (by the encoder position). Pressed while R1/cross is held: blocks cycling until both are released |

Automatic: when the robot is enabled and the hood isn't homed, `HomeHood` runs once
(drives the hood closed until the current spikes, then zeroes the encoder).

`SysIdBindings.ENABLED = true` adds: hold circle to run the four flywheel SysId tests.

## Competition bindings (`configureCompBindings()`)

A second layout, used **instead of** `configureMechanismBindings()` (both bind L1, R1, cross and square). Switch
between them in the `RobotContainer` constructor. It also calls `configureDriveBindings()`.

Every shot below sets the flywheel and the hood, then feeds (transfer, funnel, kicker, rollers) after
`COMP_SHOT_SPINUP_SECONDS` (2 s), without checking `readyToShoot`. Releasing the button stops everything. The speeds
are constants at the top of `RobotContainer`.

| Input | What it does |
| --- | --- |
| Options (press) | Toggle the intake in/out (same as square in the normal layout) |
| L1 (hold) | Intake, as in the normal layout |
| R1 (hold) | Past our trench (`FieldGeometry.beyondTrench()`): **pass**, turning so the shooter (the robot's back) faces our alliance zone. Otherwise: flywheel and hood from the shot table for the distance to the hub (no aiming). Decided when R1 is pressed |
| L2 (hold) | Flywheel speed follows how far L2 is pressed: 0 to `L2_SHOT_MAX_RPM` (5000). Hood closed |
| Cross (hold) | Flywheel at `FIXED_SHOT_RPM` (2500). Hood closed |
| Square (hold) | Pass: hood fully open, flywheel at `PASS_RPM` (4000), no aiming |
| Create (hold) | Run rollers, transfer, funnel and kicker backwards to clear a stuck ball |
| Circle (press) | Toggle pointing the shooter at the hub (`aimAtHub`, "Aim At Hub", the same command as the `aim to hub` auto step): the left stick still drives, the robot turns so its **back** (the shooter) faces the hub, right-stick turning is ignored, R2 slows down to 10%. Press again to turn it off. An R1 pass also turns it off (it takes the drivebase) |

With vision off, R1's "distance to the hub" is `MANUAL_SHOOTING_DISTANCE`, and the trench check uses the
odometry-only pose.

## PathPlanner named commands

Registered in `RobotContainer.configureNamedCommands()`. The names must match the `.auto` / `.path` files exactly.

| Name | Command | Ends by itself? |
| --- | --- | --- |
| `shoot to hub` | `shootWhenReady` (spin up + aim; feed once ready or after 1.5 s) | after 6 s |
| `aim to hub` | `AimDriving`: turns the robot's back (the shooter) to the hub | after 0.5 s |
| `open intake` | `IntakeFullExtension` | after 0.6 s |
| `intake` | same as L1 (rollers + intake wiggle + slow drive) | **never** |
| `eject` | outtake | after 1 s |
| `warm up shooter` | sets the flywheel to the RPM for the current distance and ends; the flywheel keeps spinning until the shot | instantly |
| `warm up shooter bump` | flywheel held at the RPM for 3 m (`AUTO_BUMP_SHOOTING_DISTANCE`) | **never** |
| `warm up shooter trench` | flywheel held at the RPM for 7 m (`AUTO_TRENCH_SHOOTING_DISTANCE`) | **never** |
| `start rollers` | rollers on at `RollerConstants.DUTY_CYCLE` (they stay on) | instantly |
| `stop rollers` | rollers off | instantly |

**Building autos:** a command that never ends must go in a **deadline** group (the path first, so the path decides
when the step ends) or a **race**, never a **parallel** group, which waits for every command and so never ends.
A race ends as soon as any of its commands ends, so a race with `eject` stops the path after 1 s.

## Dashboard

- Auto chooser `chooser` and side chooser `sideChooser` (right = as drawn, left = mirrored). While disabled, the
  chosen auto is drawn on the `Field` widget.
- Values published every loop: see `DashboardPublisher.update()`.
- The Elastic layout is `src/main/deploy/ElasticLayout.json`; the robot serves it on port 5800.
