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

Automatic: when the robot is enabled outside auto and the hood isn't homed, `HomeHood` runs once
(drives the hood closed until the current spikes, then zeroes the encoder). In auto the `home hood` named command,
or else the first `shoot to hub`, homes the hood instead: homing started on its own would cancel the auto, which owns
the hood.

Automatic, both layouts: while teleop is enabled, the flywheel's default command ("Flywheel Idle") holds
`RobotContainer.FLYWHEEL_IDLE_RPM` (2000) between shots, so a shot spins up from there instead of from 0. After a shot it
coasts down to the idle speed rather than braking. Tune it live as `Tuning/Shooter/Flywheel Idle RPM` (0 turns it
off). Not in auto, and off when `SysIdBindings.ENABLED` is true.

`SysIdBindings.ENABLED = true` adds: hold circle to run the four flywheel SysId tests.

## Competition bindings (`configureCompBindings()`)

A second layout, used **instead of** `configureMechanismBindings()` (both bind L1, R1, cross, square and circle).
Switch between them in the `RobotContainer` constructor, which calls `configureDriveBindings()` for both. This is the
layout the robot uses now.

Every shot below sets the flywheel and the hood, then feeds (transfer, funnel, kicker, rollers: `compFeed()`) after
`COMP_SHOT_SPINUP_SECONDS` (2 s), without checking `readyToShoot`, until the button is released. The speeds are
constants at the top of `RobotContainer`.

- **Intake and shots overlap.** The comp feed shares the rollers with the L1 intake (`RunRollers.whenFree`), so L1
  during a shot, or a shot during L1, doesn't cancel the other. While both run, the intake drives the rollers; when
  L1 is released the feed takes them over.
- **Agitating while the intake is out.** In teleop (both layouts), whenever the intake was last sent out and nothing
  else is using the slide or the rollers (so not while L1 is held), `agitateIntake` rocks the slide between fully
  open and `AGITATE_FRACTION` (85%) of open and runs the rollers forward. L1, the intake toggle's retract and create
  take over from it; it starts again when they let go and the intake is still out. A shot's feed leaves the rollers
  to it. Turn it off with `INTAKE_AGITATE_ENABLED`; tune it live with "/Tuning/Intake/Agitate Fraction".
- **X-lock while feeding.** While a comp shot feeds, the wheels hold an X when the driver isn't moving the robot
  (`xLockWhileShooting`; turn it off with `X_LOCK_WHEN_SHOOTING_ENABLED`). Moving the stick still drives.
- **Hood homing first.** R1, cross and square wait while the hood is homing (right after enable). A button held
  through homing starts its shot when homing ends.

| Input | What it does |
| --- | --- |
| Triangle (press) | Toggle the intake in/out (same as square in the normal layout). Once it's out, it agitates (see above) |
| L1 (hold) | Intake, as in the normal layout. Also slows the robot while it is aiming (circle or R1). Released with the intake out: agitating starts |
| R1 (hold) | Decided when R1 is pressed. Past our trench (`FieldGeometry.beyondTrench()`): **pass** (hood fully open, `PASS_RPM`), turning the shooter (the robot's back) toward our alliance zone. Otherwise: flywheel and hood from the shot table for the distance to the hub, turning the shooter to the hub (with vision on). The left stick still drives. Feeds after 2 s, aimed or not |
| L2 (hold) | **Not bound** (commented out). When bound: flywheel speed follows how far L2 is pressed, 0 to `L2_SHOT_MAX_RPM` (5000). Hood closed |
| Cross (hold) | Flywheel at `FIXED_SHOT_RPM` (2780). Hood closed. No aiming |
| Circle (hold) | Flywheel at `CIRCLE_SHOT_RPM` (3000), for shooting from the trench. Hood closed. No aiming |
| Square (hold) | Pass: hood fully open, flywheel at `PASS_RPM` (4000). No aiming |
| Create (hold) | Run rollers, transfer, funnel and kicker backwards to clear a stuck ball. Cancels a running shot |

With vision on, R1's hub shot reads the distance to the hub every loop from the fused pose. The shot table in
`FlywheelConstants` covers 3 m to 5 m; closer or farther uses the nearest end of the table. With vision off, the
distance is `MANUAL_SHOOTING_DISTANCE`, the hub shot doesn't aim or check the aim, and the trench check uses the
odometry-only pose.

## PathPlanner named commands

Registered in `RobotContainer.configureNamedCommands()`. The names must match the `.auto` / `.path` files exactly.

| Name | Command | Ends by itself? |
| --- | --- | --- |
| `shoot to hub` | `autoShot`: the R1 comp shot with the aim inside the shot, feeding once `readyToShoot()` (at most `COMP_SHOT_SPINUP_SECONDS`); passes past the trench. Homes the hood first if needed | after 4 s (plus homing) |
| `home hood` | homes the hood if it isn't homed (at most `AUTO_HOOD_HOMING_MAX_SECONDS`). Put it in the first path's `deadline` group | when homed |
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

A path needs every subsystem its event markers use, so it can't share a group with a command that uses one of them:
the auto fails to load ("Skipping broken auto ... cannot require the same subsystems" in the console) and is left out
of the chooser. For example, a path with a `start rollers` / `stop rollers` marker can't be grouped with `intake`,
`eject` or `start rollers`. Put that command on the path as a marker instead. Markers that share a subsystem replace
each other: the later one cancels the earlier one. `shoot auto part 1 eject` and `shoot auto part 2 eject` are copies
made this way.

## Dashboard

- Auto chooser `chooser` and side chooser `sideChooser` (right = as drawn, left = mirrored). While disabled, the
  chosen auto is drawn on the `Field` widget.
- Values published every loop: see `DashboardPublisher.update()`.
- The Elastic layout is `src/main/deploy/ElasticLayout.json`; the robot serves it on port 5800.
