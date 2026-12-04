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
| L1 (hold) | Intake: rollers forward (they unjam themselves on a stall), intake slide out, drive slower |
| R1 (hold) | Shoot: flywheel + hood for the distance to the hub, aim (vision on only). Once `readyToShoot`: feed (transfer + kicker + rollers) and cycle the intake |
| Cross (hold) | Manual shot: flywheel RPM and hood from the dashboard ("Manual Flywheel RPM", "Manual Hood Percent"). Intake cycling starts after 2 s held. No aiming, no pose check |
| Circle (hold) | Feed ("Manual Shot Feed"), used with cross. Also X-locks the wheels |
| Triangle (hold) | Outtake: intake out (if it isn't), rollers backwards, transfer backwards outside the alliance zone |
| Square (press) | While cycling: stop cycling and pull the intake in. Otherwise: toggle the intake in/out (by the encoder position). Pressed while R1/cross is held: blocks cycling until both are released |

Automatic: when the robot is enabled and the hood isn't homed, `HomeHood` runs once
(drives the hood closed until the current spikes, then zeroes the encoder).

`SysIdBindings.ENABLED = true` adds: hold circle to run the four flywheel SysId tests.

## PathPlanner named commands

Registered in `RobotContainer.configureNamedCommands()`. The names must match the `.auto` / `.path` files exactly.

| Name | Command |
| --- | --- |
| `shoot to hub` | `shootWhenReady` (spin up + aim; feed once ready or after 1.5 s), 6 s timeout |
| `aim to hub` | `AimDriving` at the hub, 0.5 s timeout |
| `open intake` | `IntakeFullExtension`, 0.6 s timeout |
| `intake` | same as L1 (rollers + intake slide + slow drive) |
| `eject` | outtake, 1 s timeout |
| `warm up shooter bump` | flywheel spun up for 3 m (`AUTO_BUMP_SHOOTING_DISTANCE`) |
| `warm up shooter trench` | flywheel spun up for 7 m (`AUTO_TRENCH_SHOOTING_DISTANCE`) |
| `start rollers` | rollers on at `RollerConstants.DUTY_CYCLE` (stays on) |
| `stop rollers` | rollers off |

The autos also use **`warm up shooter`**, which is not registered (see `KNOWN_ISSUES.md`).

## Dashboard

- Auto chooser `chooser` and side chooser `sideChooser` (right = as drawn, left = mirrored). While disabled, the
  chosen auto is drawn on the `Field` widget.
- Values published every loop: see `DashboardPublisher.update()`.
- The Elastic layout is `src/main/deploy/ElasticLayout.json`; the robot serves it on port 5800.
