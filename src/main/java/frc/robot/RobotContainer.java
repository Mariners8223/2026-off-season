package frc.robot;

import java.util.function.Supplier;

import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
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
import frc.robot.subsystems.Intake.rackAndPinion.RackAndPinionSubsystem;
import frc.robot.subsystems.Intake.rackAndPinion.SlightlyOpenAndCloseIntake;
import frc.robot.subsystems.Intake.transfer.TransferOn;
import frc.robot.subsystems.Intake.transfer.TransferReverse;
import frc.robot.subsystems.Intake.transfer.TransferSubsystem;
import frc.robot.subsystems.Shooter.flywheel.FlywheelConstants;
import frc.robot.subsystems.Shooter.flywheel.FlywheelSubsystem;
import frc.robot.subsystems.Shooter.flywheel.FlywheelSysId;
import frc.robot.subsystems.Shooter.hood.HoodSubsystem;
import frc.robot.subsystems.Shooter.kicker.KickerSubsystem;
import frc.robot.subsystems.Vision.Vision;
import frc.robot.subsystems.Vision.VisionConstants;
import frc.robot.util.AutoSelector;
import frc.robot.util.DashboardPublisher;
import frc.robot.util.FieldGeometry;
import frc.robot.util.ShotReadiness;
import frc.robot.util.SysIdBindings;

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
    // #endregion

    // #region Timing
    /** Cross (manual shot): seconds to spin up before feeding starts. */
    public static final double MANUAL_SHOT_SPINUP_SECONDS = 2.0;

    /** Intake rollers: seconds to spin backwards after a stall before going forward again (see RunRollers). */
    public static final double ROLLER_UNJAM_SECONDS = 0.2;
    // #endregion

    // #region Premade commands (each get() builds a new command)
    public static Supplier<Command> homeHood;
    public static Supplier<Command> intakeWithSlowDrive;
    public static Supplier<Command> extendIntake;
    public static Supplier<Command> retractIntake;
    public static Supplier<Command> toggleIntake;
    public static Supplier<Command> outtake;
    public static Supplier<Command> shoot;
    public static Supplier<Command> manualShoot;
    public static Supplier<Command> feed;
    public static Supplier<Command> cycleIntakeWhileShooting;
    public static Supplier<Command> warmUpShooter;
    public static Supplier<Command> warmUpShooterForBump;
    public static Supplier<Command> warmUpShooterForTrench;
    public static Supplier<Command> aimAtHub;
    public static Supplier<Command> shootWhenReady;
    public static Supplier<Command> startRollers;
    public static Supplier<Command> stopRollers;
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
        configureNamedCommands();
        configureMechanismBindings();
        configureDriveBindings();
        AutoSelector.configure();
        SysIdBindings.configure(driveController, flywheelSysId); // does nothing unless SysIdBindings.ENABLED
    }

    // #region Commands

    /** Builds the premade command suppliers. */
    private static void configureCommands() {
        homeHood = () -> new HomeHood(hood).withName("Hood Homing");

        intakeWithSlowDrive = () ->
                new ParallelCommandGroup(
                        new RunRollers(rollers)
                                .alongWith(Commands.startEnd(DriveCommand::slowSpeed, DriveCommand::fullSpeed))
                                .withName("Intake"),
                        new SlightlyOpenAndCloseIntake(rackAndPinion).repeatedly());

        extendIntake = () ->
                new IntakeFullExtension(rackAndPinion)
                        .beforeStarting(() -> intakeExtended = true)
                        .withName("Extend Intake");

        retractIntake = () ->
                new IntakeFullRetraction(rackAndPinion)
                        .beforeStarting(() -> intakeExtended = false)
                        .withName("Retract Intake");

        // Uses where the rack-and-pinion really is (encoder), not where it was last sent or the intakeExtended flag,
        // so an intake that stopped partway in, or was pushed out by cycling or eject, still gets pulled back in.
        toggleIntake = () -> Commands.runOnce(() -> {
            if (!rackAndPinion.isClosed()) {
                CommandScheduler.getInstance().schedule(retractIntake.get());
            } else {
                CommandScheduler.getInstance().schedule(extendIntake.get());
            }
        });

        // Pushes the intake out (if it isn't), spins the rollers backwards, and outside the alliance zone runs the
        // transfer backwards too.
        outtake = () ->
                Commands.parallel(
                        Commands.either(Commands.none(), extendIntake.get(), () -> intakeExtended),
                        new RollersReverse(rollers),
                        Commands.either(new TransferReverse(transfer), Commands.none(),
                                () -> !FieldGeometry.inAllianceZone())
                ).withName("Outtake");

        // Spins up and sets the hood for the current distance, and aims (with vision on). Doesn't feed.
        shoot = () ->
                Commands.parallel(
                        new FlywheelCommand(flywheel, FieldGeometry::distanceFromHub),
                        new OpenHood(hood, FieldGeometry::distanceFromHub),
                        aimWhileShooting()
                ).withName("Shoot");

        // Hood and RPM come from the dashboard: "Manual Hood Percent" and "Manual Flywheel RPM". Doesn't feed.
        manualShoot = () ->
                Commands.parallel(
                        Commands.runEnd(() -> flywheel.setRPM(DashboardPublisher.getManualFlywheelRPM()),
                                flywheel::stop, flywheel),
                        Commands.runEnd(() -> hood.openToPercent(DashboardPublisher.getManualHoodPercent()),
                                hood::close, hood)
                ).withName("Manual Shoot");

        feed = () ->
                new TransferOn(transfer)
                        .alongWith(new KickerOn(kicker))
                        .alongWith(new RunRollers(rollers))
                        .withName("Feed");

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

        // Sets the flywheel speed for the current distance and ends right away, so an auto can run it next to a path
        // in a "parallel" group or from an event marker. It doesn't claim the flywheel, so it never interrupts a shot.
        // The flywheel keeps that speed until the shot's FlywheelCommand takes over (and stops it when it ends);
        // Robot.autonomousExit() stops it if auto ends first.
        warmUpShooter = () ->
                Commands.runOnce(() -> flywheel.setRPM(FlywheelConstants.getRPM(FieldGeometry.distanceFromHub())))
                        .withName("Warm Up Shooter");

        warmUpShooterForBump = () ->
                new FlywheelCommand(flywheel, () -> Constants.ShootingDistances.AUTO_BUMP_SHOOTING_DISTANCE)
                        .withName("WarmpupshooterAutoBump");

        warmUpShooterForTrench = () ->
                new FlywheelCommand(flywheel, () -> Constants.ShootingDistances.AUTO_TRENCH_SHOOTING_DISTANCE)
                        .withName("WarmpupshooterAutoTrench");

        aimAtHub = () ->
                new AimDriving(driveBase, driveController, FieldGeometry::angleToHub)
                        .withName("Aim At Hub");

        // shoot, and feed once ready (or after 1.5 s at most).
        shootWhenReady = () ->
                shoot.get().alongWith(
                                Commands.waitUntil(ShotReadiness::readyToShoot).withTimeout(1.5)
                                        .andThen(feed.get()))
                        .withName("Shoot When Ready");

        startRollers = () ->
                Commands.runOnce(() -> rollers.setDutyCycle(RollerConstants.DUTY_CYCLE), rollers)
                        .withName("Start Rollers");

        stopRollers = () ->
                Commands.runOnce(rollers::stopMotor, rollers)
                        .withName("Stop Rollers");
    }

    /** Registers the commands PathPlanner autos use. The names must match the .auto files exactly. */
    private static void configureNamedCommands() {
        NamedCommands.registerCommand("shoot to hub", shootWhenReady.get().withTimeout(6));
        NamedCommands.registerCommand("aim to hub", aimAtHub.get().withTimeout(0.5));
        NamedCommands.registerCommand("open intake", extendIntake.get().withTimeout(0.6));
        NamedCommands.registerCommand("intake", intakeWithSlowDrive.get());
        NamedCommands.registerCommand("eject", outtake.get().withTimeout(1));
        NamedCommands.registerCommand("warm up shooter", warmUpShooter.get());
        NamedCommands.registerCommand("warm up shooter bump", warmUpShooterForBump.get());
        NamedCommands.registerCommand("warm up shooter trench", warmUpShooterForTrench.get());
        NamedCommands.registerCommand("start rollers", startRollers.get());
        NamedCommands.registerCommand("stop rollers", stopRollers.get());
    }

    // #endregion

    // #region Bindings

    /** Binds the intake and shooter buttons (L1, R1, cross, circle, triangle, square). */
    private static void configureMechanismBindings() {
        driveController.L1().whileTrue(intakeWithSlowDrive.get());

        // Hold R1: spin up, set the hood and aim right away; feed and cycle the intake only once ready to shoot.
        // Cycling is skipped while cyclingBlocked (set by square), so the intake stays in even if
        // readyToShoot flickers off and on again while R1 is held.
        driveController.R1().whileTrue(shoot.get());
        Trigger r1Ready = driveController.R1().and(ShotReadiness::readyToShoot);
        r1Ready.whileTrue(feed.get());
        r1Ready.and(() -> !cyclingBlocked).whileTrue(cycleIntakeWhileShooting.get());

        // Hold cross = manual shot (the driver aims). The flywheel and hood start right away; intake cycling starts
        // after cross has been held for MANUAL_SHOT_SPINUP_SECONDS. It doesn't check the pose or the robot angle,
        // so it works even when the pose is wrong. Circle feeds.
        driveController.cross().whileTrue(manualShoot.get());
        Trigger crossSpunUp = driveController.cross().debounce(MANUAL_SHOT_SPINUP_SECONDS);
        driveController.circle().whileTrue(feed.get().withName("Manual Shot Feed"));
        crossSpunUp.and(() -> !cyclingBlocked).whileTrue(cycleIntakeWhileShooting.get());

        // Wheels in an X while feeding (R1 once ready, cross once spun up). This only sets a flag that the
        // drive commands read, so it doesn't take the drivebase and doesn't cancel the aiming in shoot.
        if (X_LOCK_WHEN_SHOOTING_ENABLED) {
            r1Ready.or(crossSpunUp).whileTrue(
                    Commands.startEnd(() -> xLockWhileShooting = true, () -> xLockWhileShooting = false)
                            .withName("X Lock While Shooting"));
        }

        // Let cycling run again once the driver lets go of both shooting buttons.
        driveController.R1().or(driveController.cross())
                .onFalse(Commands.runOnce(() -> cyclingBlocked = false));

        driveController.triangle().whileTrue(outtake.get());

        // Square: if the intake is cycling, stop cycling and pull the intake in.
        // Otherwise toggle: pull it in if it's out, push it out if it's in.
        // If it's pulling the intake in while R1 or cross is held, block cycling until both are released
        // so the cycle can't start again and push the intake back out.
        driveController.square().onTrue(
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
                }));
    }

    /**
     * Binds hood homing on enable, the teleop drive command, PS (reset heading), circle (wheels in an X) and the
     * D-pad (slow fixed-direction moves).
     */
    private static void configureDriveBindings() {
        new Trigger(RobotState::isEnabled).and(() -> !hood.isHomed()).onTrue(homeHood.get());
        new Trigger(RobotState::isTeleop).and(RobotState::isEnabled).whileTrue(
                new StartEndCommand(() -> driveBase.setDefaultCommand(new DriveCommand(driveBase, driveController)),
                        driveBase::removeDefaultCommand)
                        .ignoringDisable(true));

        driveController.PS().onTrue(driveBase.resetOnlyDirection());
        driveController.circle().whileTrue(new RunCommand(() -> driveBase.setStatesX(), driveBase));

        driveController.povRight().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.RIGHT));
        driveController.povLeft().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.LEFT));
        driveController.povUp().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.FORWARD));
        driveController.povDown().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.BACKWARDS));
        driveController.povUpLeft().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.FRONT_LEFT));
        driveController.povUpRight().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.FRONT_RIGHT));
        driveController.povDownLeft().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.BACK_LEFT));
        driveController.povDownRight().whileTrue(new MinorAdjust(driveBase, AdjustmentDirection.BACK_RIGHT));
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
}
