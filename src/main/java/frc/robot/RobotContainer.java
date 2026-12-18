package frc.robot;

import java.time.Instant;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.Drive.AimDriving;
import frc.robot.commands.Drive.DriveCommand;
import frc.robot.commands.Drive.MinorAdjust;
import frc.robot.commands.Drive.MinorAdjust.AdjustmentDirection;
import frc.robot.commands.Shooter.FlywheelCommand;
import frc.robot.commands.Shooter.HomeHood;
import frc.robot.commands.Shooter.KickerOn;
import frc.robot.commands.Shooter.OpenHood;
import frc.robot.subsystems.DriveTrain.DriveBase;
import frc.robot.subsystems.Intake.Rollers.RollerConstants;
import frc.robot.subsystems.Intake.Rollers.Rollers;
import frc.robot.subsystems.Intake.Rollers.RollersReverse;
import frc.robot.subsystems.Intake.Rollers.RunRollers;
import frc.robot.subsystems.Intake.rackAndPinion.IntakeFullExtension;
import frc.robot.subsystems.Intake.rackAndPinion.IntakeFullRetraction;
import frc.robot.subsystems.Intake.rackAndPinion.RackAndPinionConstants;
import frc.robot.subsystems.Intake.rackAndPinion.RackAndPinionConstants.RackAndPinionState;
import frc.robot.subsystems.Intake.rackAndPinion.RackAndPinionSubsystem;
import frc.robot.subsystems.Intake.rackAndPinion.SlightlyOpenAndCloseIntake;
import frc.robot.subsystems.Intake.transfer.TransferOn;
import frc.robot.subsystems.Intake.transfer.TransferReverse;
import frc.robot.subsystems.Intake.transfer.TransferSubsystem;
import frc.robot.subsystems.Shooter.flywheel.FlywheelConstants;
import frc.robot.subsystems.Shooter.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.Shooter.flywheel.FlywheelSysId;
import frc.robot.subsystems.Shooter.hood.HoodSubsystem;
import frc.robot.subsystems.Shooter.kicker.KickerConstants;
import frc.robot.subsystems.Shooter.kicker.KickerSubsystem;
import frc.robot.subsystems.Vision.Vision;
import frc.robot.subsystems.Vision.VisionConstants;
import frc.robot.util.AutoSelector;
import frc.robot.util.DashboardPublisher;
import frc.robot.util.FieldGeometry;
import frc.robot.util.ShotReadiness;
import frc.robot.util.SysIdBindings;
import frc.util.TunableNumber;

/**
 * Creates the subsystems, the reusable commands, the PathPlanner named commands and the controller bindings.
 * Everything is static so commands and utilities can reach the subsystems (e.g. RobotContainer.driveBase).
 */
public class RobotContainer {

    // #region Subsystems
    public static CommandPS5Controller driveController;
    public static DriveBase driveBase;
    public static HoodSubsystem hood;
    public static FlywheelSubsystem flywheel;
    public static KickerSubsystem kicker;
    public static TransferSubsystem transfer;
    public static RackAndPinionSubsystem rackAndPinion;
    public static Rollers rollers;
    public static Vision vision;
    public static FlywheelSysId flywheelSysId;
    // #endregion

    // #region State flags
    /** Whether the intake was last sent out (set by extendIntake / retractIntake and the cycling). */
    public static boolean intakeExtended = false;

    /** True while cycleIntakeWhileShooting runs. */
    public static boolean isCyclingIntake = false;

    /** Set by square to stop cycleIntakeWhileShooting. */
    public static boolean stopCyclingRequested = false;

    /** Set by square while cycling: when the cycling stops, pull the intake in instead of leaving it out. */
    public static boolean retractAfterCycling = false;

    /** Set by square while R1 or cross is held: no intake cycling until both are released. */
    public static boolean cyclingBlocked = false;

    /** True while a shot is feeding: DriveCommand / AimDriving hold the wheels in an X unless the driver moves a stick. */
    public static boolean xLockWhileShooting = false;

    /** Set to false to turn off the X-lock while shooting. */
    public static final boolean X_LOCK_WHEN_SHOOTING_ENABLED = true;

    /** Set to false to turn off agitating the intake while it's out and not intaking (see configureIntakeAgitate). */
    public static final boolean INTAKE_AGITATE_ENABLED = true;

    /**
     * Comp layout: toggled by circle, turned off on disable. While true, teleop driving turns the shooter (the robot's
     * back) to the hub whenever nothing else is driving.
     */
    public static boolean aimAtHubMode = false;
    // #endregion

    // #region Timing
    /** Cross (manual shot): seconds to spin up before feeding starts. */
    public static final double MANUAL_SHOT_SPINUP_SECONDS = 1.0;

    /** Intake rollers: seconds to spin backwards after a stall before going forward again (see RunRollers). */
    public static final double ROLLER_UNJAM_SECONDS = 0.2;

    /** Comp shots (configureCompBindings): seconds to spin up before feeding starts. */
    public static final double COMP_SHOT_SPINUP_SECONDS = 1;

    /**
     * "shoot to hub": the longest the first auto shot waits for the hood to home (when it isn't homed yet). Kept short
     * so a homing that never finds the hard stop doesn't use up the auto; the shot then goes on unhomed.
     */
    public static final double AUTO_HOOD_HOMING_MAX_SECONDS = 1.5;
    // #endregion

    // #region Comp shot settings
    /** Pass (square, and R1 past the trench): flywheel speed (RPM). */
    public static final double PASS_RPM = 4000;

    /** Pass (square, and R1 past the trench): hood opening, 0 (closed) to 1 (fully open). */
    public static final double PASS_HOOD_PERCENT = 1;

    /** L2 shot: flywheel speed with L2 pressed all the way (RPM). Half way gives half of this. */
    public static final double L2_SHOT_MAX_RPM = 5000;

    /** Cross shot: fixed flywheel speed (RPM). */
    public static final double FIXED_SHOT_RPM = 2200; //2730

    /** Circle shot (from the trench): fixed flywheel speed (RPM). */
    public static final double CIRCLE_SHOT_RPM = 2200; //2970

    /**
     * Teleop idle speed (RPM): between shots the flywheel holds this instead of stopping, so a shot spins up from here
     * rather than from 0 (faster, and a smaller current spike). 0 turns idling off. See configureFlywheelIdle().
     */
    public static final double FLYWHEEL_IDLE_RPM = 000;

    /** {@link #FLYWHEEL_IDLE_RPM}, editable live from AdvantageScope. */
    private static final TunableNumber flywheelIdleRpm =
            new TunableNumber("Shooter/Flywheel Idle RPM", FLYWHEEL_IDLE_RPM);
    // #endregion

    // #region Premade commands (each get() builds a new command; grouped like configureCommands())
    // Shared: used by both button layouts
    public static Supplier<Command> homeHood;
    public static Supplier<Command> intakeWithSlowDrive;
    public static Supplier<Command> extendIntake;
    public static Supplier<Command> retractIntake;
    public static Supplier<Command> toggleIntake;
    public static Supplier<Command> intakeButton;
    public static Supplier<Command> feed;
    public static Supplier<Command> agitateIntake;

    // Normal layout only (configureMechanismBindings)
    public static Supplier<Command> shoot;
    public static Supplier<Command> manualShoot;
    public static Supplier<Command> cycleIntakeWhileShooting;
    public static Supplier<Command> outtake;

    // Comp layout only (configureCompBindings)
    public static Supplier<Command> pass;
    public static Supplier<Command> compShot;
    public static Supplier<Command> l2Shot;
    public static Supplier<Command> fixedShot;
    public static Supplier<Command> circleShot;
    public static Supplier<Command> reverseFeed;

    // Comp layout (circle) and autos ("aim to hub")
    public static Supplier<Command> aimAtHub;

    // Autos only (configureNamedCommands)
    public static Supplier<Command> warmUpShooter;
    public static Supplier<Command> warmUpShooterForBump;
    public static Supplier<Command> warmUpShooterForTrench;
    public static Supplier<Command> shootWhenReady;
    public static Supplier<Command> autoShot;
    public static Supplier<Command> startRollers;
    public static Supplier<Command> stopRollers;

    /** The hood homing that runs on enable (constructor). The comp shots wait until it's done. */
    private static Command hoodHoming;
    // #endregion

    /** Creates the subsystems, then the commands, named commands, bindings and dashboard choosers (in that order). */
    public RobotContainer() {
        driveController = new CommandPS5Controller(0);
        driveBase = new DriveBase();
        hood = new HoodSubsystem();
        flywheel = new FlywheelSubsystem();
        kicker = new KickerSubsystem();
        transfer = new TransferSubsystem();
        rackAndPinion = new RackAndPinionSubsystem();
        rollers = new Rollers();

        flywheelSysId = new FlywheelSysId(flywheel);
        vision = new Vision(driveBase::addVisionMeasurement, driveBase::getPose, driveBase::getYawRateDegPerSec,
                driveBase::getTiltDeg, driveBase::getSecondsSinceOdometryUntrusted);

        configureCommands();

        // After configureCommands(): that is where homeHood is created. Bound before the comp shots, so on the first
        // enabled loop homing is scheduled before a held shot button is checked.
        hoodHoming = homeHood.get();
        // Not in auto: the running auto owns the hood (its shots use it), so starting homing would cancel the whole
        // auto. The first auto shot homes the hood itself (homeHoodIfNeeded); otherwise this runs when teleop starts.
        new Trigger(RobotState::isEnabled).and(() -> !RobotState.isAutonomous()).and(() -> !hood.isHomed())
                .onTrue(hoodHoming);
        configureNamedCommands();
        // Builds the auto chooser. Without it the chooser is empty and starting auto crashes (getAuto() reads null).
        // After configureNamedCommands(): loading the PathPlanner autos looks up their named commands.
        AutoSelector.configure();
        //configureMechanismBindings();
        configureDriveBindings();
        configureFlywheelIdle();
        configureCompBindings();
        configureIntakeAgitate();
    }

    // #region Commands

    /**
     * Builds the premade command suppliers, grouped by where they are used: shared by both button layouts, the
     * normal layout only, the comp layout only, and autos only. The order doesn't matter: a supplier only reads the
     * others when its get() is called, after all of them are set.
     */
    private static void configureCommands() {
        // ---- Shared: used by both button layouts (some by autos too) ----

        // Runs once on enable while the hood isn't homed (trigger in the constructor).
        homeHood = () -> new HomeHood(hood).withName("Hood Homing");

        // L1 in both layouts, and the "intake" auto command.
        intakeWithSlowDrive = () ->
                new ParallelCommandGroup(
                        new RunRollers(rollers)
                                .alongWith(Commands.startEnd(DriveCommand::slowSpeed, DriveCommand::fullSpeed))
                                .withName("Intake"),
                        new SlightlyOpenAndCloseIntake(rackAndPinion).repeatedly());

        // Used by toggleIntake, outtake and the "open intake" auto command.
        extendIntake = () ->
                new IntakeFullExtension(rackAndPinion)
                        .beforeStarting(() -> intakeExtended = true)
                        .withName("Extend Intake");

        // Used by toPggleIntake. Pulls the intake in and, for 1 s, runs the rollers forward so balls on the intake come
        // in with it. The rollers aren't claimed (claiming them would cancel a shot's feed), so they are only driven,
        // and stopped at the end, while no other command owns them. A comp shot's feed doesn't own them either
        // (RunRollers.whenFree), but it sends its output every loop, so it picks them up again the next loop.
        retractIntake = () ->
                new IntakeFullRetraction(rackAndPinion)
                        .raceWith(Commands.run(() -> {
                            if (rollers.getCurrentCommand() == null) rollers.setDutyCycle(RollerConstants.DUTY_CYCLE);
                        }).withTimeout(1))
                        .beforeStarting(() -> intakeExtended = false)
                        .finallyDo(() -> {
                            if (rollers.getCurrentCommand() == null) rollers.stopMotor();
                        })
                        .withName("Retract Intake");

        // Used by intakeButton.
        // Uses where the rack-and-pinion really is (encoder), not where it was last sent or the intakeExtended flag,
        // so an intake that stopped partway in, or was pushed out by cycling or eject, still gets pulled back in.
        // The extend ends once the intake is open (IntakeFullExtension alone never ends), so the rack-and-pinion is
        // free again and agitating (configureIntakeAgitate) can start.
        toggleIntake = () -> Commands.runOnce(() -> {
            if (!rackAndPinion.isClosed()) {
                CommandScheduler.getInstance().schedule(retractIntake.get());
            } else {
                CommandScheduler.getInstance().schedule(extendIntake.get()
                        .until(rackAndPinion::isOpen)
                        .withTimeout(RackAndPinionConstants.EXTEND_MAX_SECONDS));
            }
        });

        // The intake button (square, or options in the comp bindings): if the intake is cycling, stop cycling and
        // pull the intake in. Otherwise toggle: pull it in if it's out, push it out if it's in.
        // If it's pulling the intake in while R1 or cross is held, block cycling until both are released
        // so the cycle can't start again and push the intake back out.
        intakeButton = () ->
                Commands.runOnce(() -> {
                    boolean shootingHeld =
                            driveController.getHID().getR1Button() || driveController.getHID().getCrossButton();
                    if (isCyclingIntake) {
                        retractAfterCycling = true;
                        stopCyclingRequested = true;
                        if (shootingHeld) cyclingBlocked = true;
                    } else {
                        if (shootingHeld && !rackAndPinion.isClosed()) cyclingBlocked = true;
                        CommandScheduler.getInstance().schedule(toggleIntake.get());
                    }
                });

        // Transfer, funnel, kicker and rollers toward the flywheel. R1 and circle in the normal layout, and
        // shootWhenReady. (The comp shots use compFeed(), which shares the rollers with the intake.)
        feed = () ->
                new TransferOn(transfer)
                        .alongWith(new KickerOn(kicker))
                        // .alongWith(new RunRollers(rollers))
                        .withName("Feed");

        // Started by configureIntakeAgitate while the intake is out and nothing else uses it or the rollers (so not
        // while L1 is intaking). Rocks the intake between fully open and AGITATE_FRACTION of open, and runs the rollers
        // forward, to keep balls moving toward the transfer. Clears the stall lock once at the start, like
        // cycleIntakeWhileShooting; a stall during agitating stops the slide until the next start.
        // Claims the rollers, so a comp shot's feed (RunRollers.whenFree) leaves them to this command, which runs them
        // forward too. Never ends by itself; the intake button, L1 or create (reverse feed) take over from it.
        agitateIntake = () ->
                Commands.parallel(
                        Commands.runOnce(rackAndPinion::clearStall).andThen(
                                new SlightlyOpenAndCloseIntake(rackAndPinion, rackAndPinion::getAgitatePosition,
                                        RackAndPinionConstants.AGITATE_HOLD_SECONDS).repeatedly()),
                        new RunRollers(rollers))
                        .withName("Agitate Intake");

        // ---- Normal layout only (configureMechanismBindings) ----

        // R1 (and inside shootWhenReady). Spins up and sets the hood for the current distance, and aims (with vision
        // on). Doesn't feed.
        shoot = () ->
                Commands.parallel(
                        new FlywheelCommand(flywheel, FieldGeometry::distanceFromHub),
                        new OpenHood(hood, FieldGeometry::distanceFromHub),
                        aimWhileShooting()
                ).withName("Shoot");

        // Cross. Hood and RPM come from the dashboard: "Manual Hood Percent" and "Manual Flywheel RPM". Doesn't feed.
        manualShoot = () ->
                Commands.parallel(
                        Commands.runEnd(() -> flywheel.setRPM(DashboardPublisher.getManualFlywheelRPM()),
                                flywheel::stop, flywheel),
                        Commands.runEnd(() -> hood.openToPercent(DashboardPublisher.getManualHoodPercent()),
                                hood::close, hood)
                ).withName("Manual Shoot");

        // R1 once ready, cross once spun up.
        // Moves the intake back and forth while shooting to push balls toward the transfer:
        // full out, wait CYCLE_OPEN_HOLD_SECONDS, part way in, wait CYCLE_PULLED_IN_HOLD_SECONDS, repeat.
        // Clears the stall lock first (otherwise a stall from earlier makes every move get ignored),
        // claims the rack-and-pinion, and goes back to fully out when it ends.
        // Square stops it and pulls the intake back in instead (retractAfterCycling).
        cycleIntakeWhileShooting = () ->
                Commands.sequence(
                        Commands.runOnce(rackAndPinion::clearStall, rackAndPinion),
                        Commands.repeatingSequence(
                                Commands.runOnce(rackAndPinion::extend, rackAndPinion),
                                Commands.waitSeconds(RackAndPinionConstants.CYCLE_OPEN_HOLD_SECONDS),
                                Commands.runOnce(() -> rackAndPinion.extendTo(rackAndPinion.getShootingCyclePosition()),
                                        rackAndPinion),
                                Commands.waitSeconds(RackAndPinionConstants.CYCLE_PULLED_IN_HOLD_SECONDS)))
                        .finallyDo(() -> {
                            if (retractAfterCycling) {
                                // Square was pressed while cycling: pull the intake back in.
                                rackAndPinion.clearStall();
                                rackAndPinion.retract();
                                intakeExtended = false;
                            } else {
                                rackAndPinion.extend();
                                intakeExtended = true;
                            }
                        })
                        .alongWith(Commands.startEnd(() -> isCyclingIntake = true, () -> isCyclingIntake = false))
                        .until(() -> stopCyclingRequested)
                        .beforeStarting(() -> {
                            stopCyclingRequested = false;
                            retractAfterCycling = false;
                        })
                        .withName("cycleIntakeWhileShooting");

        // Triangle (and the "eject" auto command).
        // Pushes the intake out (if it isn't), spins the rollers backwards, and outside the alliance zone runs the
        // transfer backwards too.
        outtake = () ->
                Commands.parallel(
                        Commands.either(Commands.none(), extendIntake.get(), () -> intakeExtended),
                        new RollersReverse(rollers),
                        Commands.either(new TransferReverse(transfer), Commands.none(),
                                () -> !FieldGeometry.inAllianceZone())
                ).withName("Outtake");

        // ---- Comp layout only (configureCompBindings) ----
        // Each shot sets the flywheel and the hood, then feeds (compFeed) after COMP_SHOT_SPINUP_SECONDS (without
        // checking whether it is ready), until the button is released.

        // Square (and R1 past the trench). Hood fully open, flywheel at PASS_RPM. Doesn't aim.
        pass = () ->
                spinUpThenFeed(flywheelAtRPM(() -> PASS_RPM), hoodAtPercent(PASS_HOOD_PERCENT))
                        .withName("Pass");

        // R1. Which shot is decided when the command starts:
        // - past our trench: pass, turning the shooter (the robot's back) toward our alliance zone.
        // - otherwise: flywheel and hood from the shot table for the distance to the hub, turning the shooter to the
        //   hub. With vision off the pose isn't known, so it doesn't aim.
        // The aiming runs as a proxy so the shot doesn't own the drivebase: when R1 is released, normal driving (or
        // circle's aim) comes back.
        compShot = () ->
                Commands.either(
                        pass.get().alongWith(aimAsProxy(FieldGeometry::shooterAngleToAllianceZone)),
                        spinUpThenFeed(new FlywheelCommand(flywheel, FieldGeometry::distanceFromHub),
                                new OpenHood(hood, FieldGeometry::distanceFromHub))
                                .alongWith(VisionConstants.VISION_ENABLED
                                        ? aimAsProxy(FieldGeometry::shooterAngleToHub)
                                        : Commands.none()),
                        FieldGeometry::beyondTrench)
                        .withName("Comp Shot");

        // L2. Flywheel speed follows how far L2 is pressed (0 to L2_SHOT_MAX_RPM); hood closed.
        l2Shot = () ->
                spinUpThenFeed(
                        flywheelAtRPM(() -> L2_SHOT_MAX_RPM * MathUtil.clamp(driveController.getL2Axis(), 0, 1)),
                        hoodAtPercent(0))
                        .withName("L2 Shot");

        // Cross. Flywheel at FIXED_SHOT_RPM; hood closed.
        fixedShot = () ->
                spinUpThenFeed(flywheelAtRPM(() -> FIXED_SHOT_RPM), hoodAtPercent(0))
                        .withName("Fixed Shot");

        // Circle (from the trench). Flywheel at CIRCLE_SHOT_RPM; hood closed.
        circleShot = () ->
                spinUpThenFeed(flywheelAtRPM(() -> CIRCLE_SHOT_RPM), hoodAtPercent(0))
                        .withName("Circle Shot");

        // Create. Runs everything that carries balls to the flywheel backwards (rollers, transfer and funnel,
        // kicker), to clear a stuck ball.
        reverseFeed = () ->
                Commands.parallel(
                        new RollersReverse(rollers),
                        new TransferReverse(transfer),
                        Commands.startEnd(() -> kicker.setDutyCycle(-KickerConstants.DUTY_CYCLE), kicker::stop, kicker)
                ).withName("Reverse Feed");

        // ---- Autos only (configureNamedCommands) ----

        // "warm up shooter". Sets the flywheel speed for the current distance and ends right away, so an auto can run
        // it next to a path in a "parallel" group or from an event marker. It doesn't claim the flywheel, so it never
        // interrupts a shot. The flywheel keeps that speed until the shot's FlywheelCommand takes over (and stops it
        // when it ends); Robot.autonomousExit() stops it if auto ends first.
        warmUpShooter = () ->
                Commands.runOnce(() -> flywheel.setRPM(FlywheelConstants.getRPM(FieldGeometry.distanceFromHub())))
                        .withName("Warm Up Shooter");

        // "warm up shooter bump"
        warmUpShooterForBump = () ->
                new FlywheelCommand(flywheel, () -> Constants.ShootingDistances.AUTO_BUMP_SHOOTING_DISTANCE)
                        .withName("WarmpupshooterAutoBump");

        // "warm up shooter trench"
        warmUpShooterForTrench = () ->
                new FlywheelCommand(flywheel, () -> Constants.ShootingDistances.AUTO_TRENCH_SHOOTING_DISTANCE)
                        .withName("WarmpupshooterAutoTrench");

        // "aim to hub", and circle's aim-at-hub mode in the comp layout. The left stick still drives; the robot turns
        // so its back, where the shooter is, faces the hub. Never ends by itself.
        aimAtHub = () ->
                new AimDriving(driveBase, driveController, FieldGeometry::shooterAngleToHub)
                        .withName("Aim At Hub");

        // shoot, and feed once ready (or after 1.5 s at most). Was "shoot to hub" before autoShot; not used right now.
        shootWhenReady = () ->
                shoot.get().alongWith(
                                Commands.waitUntil(ShotReadiness::readyToShoot).withTimeout(1.5)
                                        .andThen(feed.get()))
                        .withName("Shoot When Ready");

        // "shoot to hub". Like R1 (compShot), with two differences:
        // - the aim runs inside the shot instead of as a proxy: during auto the auto owns the drivebase, so a proxied
        //   aim would be scheduled on its own and cancel the whole auto.
        // - the hub shot feeds as soon as ShotReadiness says it's ready (aimed, hood and flywheel there), and after
        //   COMP_SHOT_SPINUP_SECONDS at the latest, instead of always waiting that long. Autos are short on time, and
        //   a "warm up shooter" marker before the shot often has the flywheel at speed already.
        //   The pass keeps the fixed wait: ShotReadiness checks the aim at the hub, not at the alliance zone.
        autoShot = () ->
                Commands.either(
                        pass.get().alongWith(
                                new AimDriving(driveBase, driveController, FieldGeometry::shooterAngleToAllianceZone)),
                        Commands.parallel(
                                new FlywheelCommand(flywheel, FieldGeometry::distanceFromHub),
                                new OpenHood(hood, FieldGeometry::distanceFromHub),
                                Commands.waitUntil(ShotReadiness::readyToShoot)
                                        .withTimeout(COMP_SHOT_SPINUP_SECONDS)
                                        .andThen(compFeed()),
                                VisionConstants.VISION_ENABLED
                                        ? new AimDriving(driveBase, driveController, FieldGeometry::shooterAngleToHub)
                                        : Commands.none()),
                        FieldGeometry::beyondTrench)
                        .withName("Auto Shot");

        // "start rollers"
        startRollers = () ->
                Commands.runOnce(() -> rollers.setDutyCycle(RollerConstants.DUTY_CYCLE), rollers)
                        .withName("Start Rollers");

        // "stop rollers"
        stopRollers = () ->
                Commands.runOnce(rollers::stopMotor, rollers)
                        .withName("Stop Rollers");
    }

    /**
     * Builds a command that holds the flywheel at a speed until it ends, then stops it.
     *
     * @param rpm the flywheel speed (RPM), read every loop; 0 or less stops the flywheel
     * @return the command (never ends by itself)
     */
    private static Command flywheelAtRPM(DoubleSupplier rpm) {
        return Commands.runEnd(() -> flywheel.setRPM(rpm.getAsDouble()), flywheel::stop, flywheel);
    }

    /**
     * Builds a command that holds the hood at a fixed opening until it ends, then closes it.
     *
     * @param percent 0 (closed) to 1 (fully open)
     * @return the command (never ends by itself)
     */
    private static Command hoodAtPercent(double percent) {
        return Commands.runEnd(() -> hood.openToPercent(percent), hood::close, hood);
    }

    /**
     * Builds a comp shot: runs the flywheel and hood commands, starts the kicker after 0.8 s, and after 5 s runs the
     * whole feed ({@link #compFeed()}), without checking whether the shot is ready.
     * The kicker and the feed run one after the other in one branch: compFeed also needs the kicker, and two commands
     * in a parallel group can't need the same subsystem.
     *
     * @param flywheelCommand keeps the flywheel at the shot's speed (must not end by itself)
     * @param hoodCommand     keeps the hood at the shot's angle (must not end by itself)
     * @return the command (never ends by itself)
     */
    private static Command spinUpThenFeed(Command flywheelCommand, Command hoodCommand) {
        return Commands.parallel(
                flywheelCommand,
                hoodCommand,
                Commands.waitSeconds(0.8).andThen(
                        new KickerOn(kicker).withTimeout(5 - 0.8),
                        compFeed()));

    }

    /**
     * Builds the comp shots' feed: transfer, funnel and kicker toward the flywheel, plus the rollers. The rollers are
     * shared ({@link RunRollers#whenFree}), so the shot and the L1 intake don't cancel each other. While it runs, the
     * wheels hold an X when the driver isn't moving them ({@link #xLockWhileShooting}), unless
     * {@link #X_LOCK_WHEN_SHOOTING_ENABLED} is false.
     *
     * @return the command (never ends by itself)
     */
    private static Command compFeed() {
        return Commands.parallel(
                new TransferOn(transfer),
                new KickerOn(kicker),
                // RunRollers.whenFree(rollers),
                Commands.startEnd(() -> xLockWhileShooting = X_LOCK_WHEN_SHOOTING_ENABLED,
                        () -> xLockWhileShooting = false));
    }

    /**
     * Builds the aiming part of an R1 shot: AimDriving toward the angle (the left stick still drives), run as a proxy
     * so the shot doesn't own the drivebase. When the shot ends, the aim is cancelled and normal driving (or circle's
     * aim) comes back; a D-pad move cancels only the aim, not the shot.
     *
     * @param angleRad the heading to face (field, radians), read every loop
     * @return the command (never ends by itself)
     */
    private static Command aimAsProxy(Supplier<Double> angleRad) {
        return new AimDriving(driveBase, driveController, angleRad).asProxy();
    }

    /**
     * Builds the hood homing step used in auto ("home hood", and the start of "shoot to hub"): homes the hood (for at
     * most {@link #AUTO_HOOD_HOMING_MAX_SECONDS}) if it isn't homed yet, otherwise does nothing. The homing on enable
     * doesn't run in auto, so autos home the hood with this.
     *
     * @return the command (ends when the hood is homed, or right away if it already was)
     */
    private static Command homeHoodIfNeeded() {
        return Commands.either(
                Commands.none(),
                homeHood.get().withTimeout(AUTO_HOOD_HOMING_MAX_SECONDS),
                hood::isHomed);
    }

    /** Registers the commands PathPlanner autos use. The names must match the .auto files exactly. */
    private static void configureNamedCommands() {
        NamedCommands.registerCommand("shoot to hub", homeHoodIfNeeded().andThen(autoShot.get().withTimeout(4)));
        // Run next to an auto's first path, so the first shot doesn't spend its time homing.
        NamedCommands.registerCommand("home hood", homeHoodIfNeeded());
        NamedCommands.registerCommand("aim to hub", aimAtHub.get().withTimeout(0.5));
        NamedCommands.registerCommand("open intake", extendIntake.get().withTimeout(0.6));
        NamedCommands.registerCommand("intake", intakeWithSlowDrive.get()
        
        );
        NamedCommands.registerCommand("eject", outtake.get().withTimeout(1));
        NamedCommands.registerCommand("warm up shooter", fixedShot.get().withTimeout(15));
        NamedCommands.registerCommand("warm up shooter bump", warmUpShooterForBump.get());
        NamedCommands.registerCommand("warm up shooter trench", warmUpShooterForTrench.get());
        NamedCommands.registerCommand("start rollers", startRollers.get());
        NamedCommands.registerCommand("stop rollers", stopRollers.get());
    }

    // #endregion

    // #region Bindings

    /** Binds the intake and shooter buttons (L1, R1, cross, circle, triangle, square). */
    private static void configureMechanismBindings() {
        // driveController.L1().whileTrue(intakeWithSlowDrive.get());

        // Hold R1: spin up, set the hood and aim right away; feed and cycle the intake only once ready to shoot.
        // Cycling is skipped while cyclingBlocked (set by square), so the intake stays in even if
        // readyToShoot flickers off and on again while R1 is held.
        // driveController.R1().whileTrue(shoot.get());
        // Trigger r1Ready = driveController.R1().and(ShotReadiness::readyToShoot);
        // r1Ready.whileTrue(feed.get());
        //r1Ready.and(() -> !cyclingBlocked).whileTrue(cycleIntakeWhileShooting.get());

        // Hold cross = manual shot (the driver aims). The flywheel and hood start right away; intake cycling starts
        // after cross has been held for MANUAL_SHOT_SPINUP_SECONDS. It doesn't check the pose or the robot angle,
        // so it works even when the pose is wrong. Circle feeds.
        driveController.cross().whileTrue(manualShoot.get());
        // Trigger crossSpunUp = driveController.cross().debounce(MANUAL_SHOT_SPINUP_SECONDS);
        driveController.circle().whileTrue(
                feed.get()//alongWith(cycleIntakeWhileShooting.get())
                .withName("Manual Shot Feed"));
        //crossSpunUp.and(() -> !cyclingBlocked).whileTrue(cycleIntakeWhileShooting.get());

        // Wheels in an X while feeding (R1 once ready, cross once spun up). This only sets a flag that the
        // drive commands read, so it doesn't take the drivebase and doesn't cancel the aiming in shoot.
        // if (X_LOCK_WHEN_SHOOTING_ENABLED) {
        //     r1Ready.or(crossSpunUp).whileTrue(
        //             Commands.startEnd(() -> xLockWhileShooting = true, () -> xLockWhileShooting = false)
        //                     .withName("X Lock While Shooting"));
        // }

        // Let cycling run again once the driver lets go of both shooting buttons.
        driveController.R1().or(driveController.cross())
                .onFalse(Commands.runOnce(() -> cyclingBlocked = false));

        // driveController.triangle().whileTrue(outtake.get());

        // driveController.square().onTrue(intakeButton.get());
    }

    /**
     * Binds hood homing on enable, the teleop drive command, PS (reset heading), circle (wheels in an X) and the
     * D-pad (slow fixed-direction moves).
     */
    private static void configureDriveBindings() {
        new Trigger(RobotState::isTeleop).and(RobotState::isEnabled).whileTrue(
                new StartEndCommand(() -> driveBase.setDefaultCommand(new DriveCommand(driveBase, driveController)),
                        driveBase::removeDefaultCommand)
                        .ignoringDisable(true));

        driveController.PS().onTrue(driveBase.resetOnlyDirection());

        driveController.povRight().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.RIGHT));
        driveController.povLeft().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.LEFT));
        driveController.povUp().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.FORWARD));
        driveController.povDown().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.BACKWARDS));
        driveController.povUpLeft().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.FRONT_LEFT));
        driveController.povUpRight().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.FRONT_RIGHT));
        driveController.povDownLeft().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.BACK_LEFT));
        driveController.povDownRight().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.BACK_RIGHT));
    }

    /**
     * While teleop is enabled, makes {@link FlywheelSubsystem#holdIdleSpeed} the flywheel's default command, so
     * between shots the flywheel holds {@link #FLYWHEEL_IDLE_RPM} (tunable live as "Shooter/Flywheel Idle RPM")
     * instead of stopping. Teleop only: in auto it would override
     * "warm up shooter", which sets the speed without owning the flywheel. Skipped with {@link SysIdBindings#ENABLED},
     * since each SysId test has to start from a stopped flywheel.
     */
    private static void configureFlywheelIdle() {
        if (SysIdBindings.ENABLED) {
            return;
        }
        // Stops when cancelled (on disable too), or the idle target would stay set and spin the flywheel at the
        // next enable. A shot that interrupts it costs one loop (20 ms) of coasting before its own speed is sent.
        Command idle = Commands.runEnd(() -> flywheel.holdIdleSpeed(flywheelIdleRpm.get()), flywheel::stop, flywheel)
                .withName("Flywheel Idle");
        new Trigger(RobotState::isTeleop).and(RobotState::isEnabled).whileTrue(
                new StartEndCommand(() -> flywheel.setDefaultCommand(idle), flywheel::removeDefaultCommand)
                        .ignoringDisable(true));
    }

    /**
     * In teleop, starts {@link #agitateIntake} whenever the intake was last sent out (not CLOSE) and no command is
     * using the rack-and-pinion or the rollers. "Not intaking" comes from that: L1 owns both. Whatever takes either
     * one over (L1, the intake button's retract, create) stops agitating; when it lets go and the intake is still out,
     * agitating starts again. Teleop only: a running auto owns both, and starting this would cancel it. Does nothing
     * when {@link #INTAKE_AGITATE_ENABLED} is false.
     */
    private static void configureIntakeAgitate() {
        if (!INTAKE_AGITATE_ENABLED) {
            return;
        }
        new Trigger(RobotState::isTeleop).and(RobotState::isEnabled)
                .and(() -> rackAndPinion.getState() != RackAndPinionState.CLOSE)
                .and(() -> rackAndPinion.getCurrentCommand() == null && rollers.getCurrentCommand() == null)
                .onTrue(agitateIntake.get());
    }

    // #endregion

    /**
     * Builds the aiming part of shoot. With vision on, the robot turns to the shooting angle (AimDriving). With vision
     * off the pose isn't known, so it doesn't aim at all: the returned command doesn't take the drivebase, and the
     * normal drive command keeps running.
     *
     * @return the aiming command, or a command that does nothing with vision off
     */
    private static Command aimWhileShooting() {
        if (!VisionConstants.VISION_ENABLED) {
            return Commands.none();
        }
        return new AimDriving(driveBase, driveController, FieldGeometry::getShootingAngle);
    }

    /**
     * Competition bindings: options (intake toggle), L1 (intake), the comp shots on R1, cross and square, create
     * (reverse feed) and circle (aim-at-hub mode). L2 is not bound. Meant to be used instead of
     * configureMechanismBindings(), which binds L1, R1, cross, square and circle too.
     */
    private static void configureCompBindings() {
        // The shots wait while the hood is homing (right after enable), since they would cancel it. A shot button
        // held during homing starts its shot as soon as homing ends.
        Trigger hoodNotHoming = new Trigger(() -> !hoodHoming.isScheduled());
        // driveController.square().onTrue(toggleIntake.get());

        // driveController.triangle().onTrue(intakeButton.get());

        
        // Hold L1: intake. The comp shots share the rollers with it, so intaking and shooting can overlap.
        // driveController.L1().whileTrue(intakeWithSlowDrive.get());

        // Hold R1: shot-table shot at the hub, or past our trench a pass toward our alliance zone. Aims, and feeds
        // after COMP_SHOT_SPINUP_SECONDS.
        // driveController.R1().and(hoodNotHoming).whileTrue(compShot.get());

        // Hold L2: flywheel speed set by how far L2 is pressed.
        //driveController.L2().whileTrue(l2Shot.get());

        // Hold cross: fixed-speed shot, no aiming.
        driveController.cross().and(hoodNotHoming).whileTrue(fixedShot.get());

        // Hold square: pass (hood open, PASS_RPM), no aiming.
        // driveController.square().and(hoodNotHoming).whileTrue(pass.get());

        // Hold create: run the feed backwards to clear a stuck ball.
        // driveController.create().whileTrue(reverseFeed.get());

        // Hold circle: fixed-speed shot from the trench (CIRCLE_SHOT_RPM), no aiming.
        //driveController.circle().and(hoodNotHoming).whileTrue(circleShot.get());

        // driveController.circle().whileTrue(new RunCommand(() -> driveBase.setStatesX(), driveBase));        // Press circle: aim-at-hub mode on or off. While it's on, the robot turns its back (the shooter) to the hub
        // whenever the drivebase would otherwise run the normal drive command; the left stick still drives, right-stick
        // turning is ignored. An R1 shot's aim or a D-pad move takes over for as long as it runs, then the hub aim
        // comes back by itself.
        // Command circleAim = aimAtHub.get();
        // driveController.circle().onTrue(Commands.runOnce(() -> {
        //     aimAtHubMode = !aimAtHubMode;
        //     if (!aimAtHubMode) circleAim.cancel();
        // }));

        // new Trigger(() -> aimAtHubMode && driveBase.getCurrentCommand() != null
        //         && driveBase.getCurrentCommand() == driveBase.getDefaultCommand())
        //         .onTrue(circleAim);

        // Every enable starts with the mode off, so enabling never turns the robot by surprise.
        new Trigger(RobotState::isDisabled).onTrue(Commands.runOnce(() -> aimAtHubMode = false).ignoringDisable(true));
    }
}
