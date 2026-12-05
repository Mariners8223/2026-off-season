
package frc.robot;


import java.util.function.Supplier;

import org.littletonrobotics.junction.Logger;
import org.json.simple.parser.ParseException;
import com.pathplanner.lib.auto.NamedCommands; 
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;
import com.pathplanner.lib.util.FlippingUtil;
import java.io.IOException;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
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
import frc.robot.commands.Shooter.flyWheelCommand;
import frc.robot.commands.Shooter.kickerOn;
import frc.robot.commands.Shooter.homeHood;
import frc.robot.commands.Shooter.openHood;
import frc.robot.subsystems.DriveTrain.DriveBase;
import frc.robot.subsystems.Vision.Vision;
import frc.robot.subsystems.Vision.VisionConstants;
import frc.robot.subsystems.Intake.Rollers.RollerCommands;
import frc.robot.subsystems.Intake.Rollers.RollerConstants;
import frc.robot.subsystems.Intake.Rollers.Rollers;
import frc.robot.subsystems.Intake.Rollers.rollersReverse;
import frc.robot.subsystems.Intake.rackAndPinion.rackAndPinionConstants;
import frc.robot.subsystems.Intake.rackAndPinion.intakeFullExtension;
import frc.robot.subsystems.Intake.rackAndPinion.intakeFullRetraction;
import frc.robot.subsystems.Intake.rackAndPinion.rackAndPinionSubsystem;
import frc.robot.subsystems.Intake.rackAndPinion.slightlyOpenAndCloseIntake;
import frc.robot.subsystems.Intake.transfer.transferOn;
import frc.robot.subsystems.Intake.transfer.transferReverse;
import frc.robot.subsystems.Intake.transfer.transferSubsystem;
import frc.robot.subsystems.Shooter.flywheel.flyWheelsubsystem;
import frc.robot.subsystems.Shooter.hood.hoodSubsystem;
import frc.robot.subsystems.Shooter.kicker.kickerSubsystem;
import frc.robot.util.AutoSelector;
import frc.robot.util.DashboardPublisher;
import frc.robot.util.FieldGeometry;
import frc.robot.util.ShotReadiness;
import frc.robot.util.SysIdBindings;
import frc.util.HubTracker;
import frc.robot.subsystems.Shooter.flywheel.flyWheelSysID;

import java.util.ArrayList;

public class RobotContainer {


    public static CommandPS5Controller driveController;
    public static DriveBase driveBase;
    public static hoodSubsystem hood;
    public static flyWheelsubsystem flywheel;
    public static kickerSubsystem kicker;
    public static transferSubsystem transfer;
    public static rackAndPinionSubsystem rackAndPinion;
    public static Rollers rollers;
    public static Vision vision;

    public static Runnable fuelIncrementer;
    public static int fuelApproximation = 0;

    public static PathPlannerPath upLeftTrenchPath;
    public static PathPlannerPath upRightTrenchPath;

    public static boolean intakeExtended = false;
    public static boolean isCyclingIntake = false;
    public static boolean stopCyclingRequested = false;
    /** Set by square while cycling: when the cycling stops, pull the intake in instead of leaving it out. */
    public static boolean retractAfterCycling = false;
    /** Set by square while R1 or cross is held: no intake cycling until both are released. */
    public static boolean cyclingBlocked = false;
    public static boolean isShooting = false;
    /** True while a shot is feeding: DriveCommand / AimDriving hold the wheels in an X unless the driver moves a stick. */
    public static boolean xLockWhileShooting = false;
    /** Set to false to turn off the X-lock while shooting. */
    public static final boolean X_LOCK_WHEN_SHOOTING_ENABLED = true;


    public static flyWheelSysID flyWheelSysID;
    // #region Premade Commands
    public static Supplier<Command> intakeWithSlowDrive;
    public static Supplier<Command> extendIntake;
    public static Supplier<Command> retractIntake;
    public static Supplier<Command> toggleIntake;
    public static Supplier<Command> outtake;
    public static Supplier<Command> pass;
    public static Supplier<Command> shoot;
    public static Supplier<Command> shootWhileAuto;
    public static Supplier<Command> feed;
    public static Supplier<Command> cycleIntakeWhileShooting;
    public static Supplier<Command> warmpupshooterMin;
    public static Supplier<Command> warmpupshooterAutoBump;
    public static Supplier<Command> warmpupshooterAutoTrench;
    public static Supplier<Command> aimAtHub;
    public static Supplier<Command> shootWhenReady;
    public static Supplier<Command> manualShoot; 
    public static Supplier<Command> startRollers;
    public static Supplier<Command> stopRollers;
    public static Supplier<Command> Test;
    public static Supplier<Command> homeHood;
    public static Supplier<Command> toggleHood;
    public static Supplier<Command> extendHood;
    public static Supplier<Command> retractHood;

    public static boolean ishoodopen = false;

    /** Where the intake pulls back to during cycleIntakeWhileShooting (see rackAndPinionCloseAmoutWhenShooting). */
    private static double cycleHalfPosition() {
        return rackAndPinion.getShootingCyclePosition();
    }

    /** Cross (manual shot): seconds to spin up before feeding starts. */
    public static final double MANUAL_SHOT_SPINUP_SECONDS = 2.0;

    /** Intake rollers: seconds to spin backwards after a stall before going forward again (see RollerCommands). */
    public static final double ROLLER_UNJAM_SECONDS = 0.2;

    // #endregion

    public RobotContainer() {
        driveController = new CommandPS5Controller(0);
        driveBase = new DriveBase();
        hood = new hoodSubsystem();
        flywheel = new flyWheelsubsystem();
        kicker = new kickerSubsystem();
        transfer = new transferSubsystem();
        rackAndPinion = new rackAndPinionSubsystem();
        rollers = new Rollers();

        flyWheelSysID = new flyWheelSysID(flywheel);
        vision = new Vision(driveBase::addVisionMeasurement, driveBase::getPose, driveBase::getYawRateDegPerSec,
                driveBase::getTiltDeg,
                driveBase::getSecondsSinceOdometryUntrusted);

        new Trigger(RobotState::isEnabled).and(() -> !hood.isHomed()).onTrue(homeHood.get());

        configureCommands();
        configureNamedCommands();
        configureMechanismBindings();
        //configureDriveBindings();
        AutoSelector.configure();
        DashboardPublisher.configure();
        SysIdBindings.configure(driveController, flyWheelSysID); // does nothing unless SysIdBindings.ENABLED
    }
    
    // #region Commands
    public static void configureCommands() {
        fuelIncrementer = () -> fuelApproximation += 3;

        homeHood = () -> new homeHood(hood).withName("Hood Homing");
 
        intakeWithSlowDrive = () ->
            new ParallelCommandGroup(
                new RollerCommands(rollers)
                    .alongWith(Commands.startEnd(DriveCommand::slowSpeed, DriveCommand::fullSpeed))
                    .withName("Intake"),
                new slightlyOpenAndCloseIntake(rackAndPinion).repeatedly());
 
        extendIntake = () ->
            new intakeFullExtension(rackAndPinion)
                .beforeStarting(() -> intakeExtended = true)
                .withName("Extend Intake");
 
        retractIntake = () ->
            new intakeFullRetraction(rackAndPinion)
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
        extendHood = () -> 
            Commands.runEnd(() -> hood.openToPercent(1), hood::close, hood)
            .beforeStarting(() -> ishoodopen = true)
            .withName("Extend hood");
        retractHood = () -> 
            Commands.runEnd(hood::close, hood::close, hood)
            .beforeStarting(() -> ishoodopen = false)
            .withName("Retract hood");

        toggleHood = () -> Commands.runOnce(() -> {
            if (ishoodopen) {
                CommandScheduler.getInstance().schedule(retractHood.get());
            } else {
                CommandScheduler.getInstance().schedule(extendHood.get());
            }
            });
 
        outtake = () ->
            Commands.parallel(
                Commands.either(Commands.none(), extendIntake.get(), () -> intakeExtended),
                new rollersReverse(rollers),
                Commands.either(new transferReverse(transfer), Commands.none(), () -> !FieldGeometry.inAllianceZone())
            ).withName("Outtake");
        pass = () ->
            Commands.parallel(
                new StartEndCommand(() -> isShooting = true, () -> isShooting = false),
                new flyWheelCommand(flywheel, FieldGeometry::passDistance),
                new openHood(hood, FieldGeometry::passDistance),
                aimWhileShooting()
            ).withName("Pass");
        shoot = () ->
            Commands.parallel(
                new StartEndCommand(() -> isShooting = true, () -> isShooting = false),
                new flyWheelCommand(flywheel, FieldGeometry::distanceFromHub),
                new openHood(hood, FieldGeometry::distanceFromHub),
                aimWhileShooting()
            ).withName("Shoot");
        manualShoot = () ->
            Commands.parallel(
                new StartEndCommand(() -> isShooting = true, () -> isShooting = false),
                // Hood and RPM come from the dashboard: "Manual Hood Percent" and "Manual Flywheel RPM".
                Commands.runEnd(() -> flywheel.setRPM(DashboardPublisher.getManualFlywheelRPM()), flywheel::stop, flywheel),
                Commands.runEnd(() -> hood.openToPercent(DashboardPublisher.getManualHoodPercent()), hood::close, hood)
            ).withName("Manual Shoot");
        shootWhileAuto = () -> Commands.runOnce(() -> {
            if (ShotReadiness.areBallsGoingIntoShooter()) {
                CommandScheduler.getInstance().schedule(shoot.get());
            } 
            });

        feed = () ->
            new transferOn(transfer)
            .alongWith(new kickerOn(kicker))
            .alongWith(new RollerCommands(rollers))
            .withName("Feed");
        // Moves the intake back and forth while shooting to push balls toward the transfer:
        // full out, wait CYCLE_HALF_SECONDS, half way in, wait CYCLE_FULL_SECONDS, repeat.
        // Clears the stall lock first (otherwise a stall from earlier makes every move get ignored),
        // claims the rack-and-pinion, and goes back to fully out when it ends.
        // Square stops it and pulls the intake back in instead (retractAfterCycling).
        cycleIntakeWhileShooting = () ->
            Commands.sequence(
                Commands.runOnce(rackAndPinion::clearStall, rackAndPinion),
                Commands.repeatingSequence(
                    Commands.runOnce(rackAndPinion::extend, rackAndPinion),
                    Commands.waitSeconds(rackAndPinionConstants.CYCLE_HALF_SECONDS),
                    Commands.runOnce(() -> rackAndPinion.extendTo(cycleHalfPosition()), rackAndPinion),
                    Commands.waitSeconds(rackAndPinionConstants.CYCLE_FULL_SECONDS)))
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
        warmpupshooterMin = () ->
            new flyWheelCommand(flywheel, () -> Constants.ConstantShootingRanges.MIN_SHOOTING_DISTANCE)
                .withName("WarmpupshooterMin");
        warmpupshooterAutoBump = () ->
            new flyWheelCommand(flywheel, () -> Constants.ConstantShootingRanges.AUTO_BUMP_SHOOTING_DISTANCE)
                .withName("WarmpupshooterAutoBump");
        warmpupshooterAutoTrench = () ->
            new flyWheelCommand(flywheel, () -> Constants.ConstantShootingRanges.AUTO_TRENCH_SHOOTING_DISTANCE)
                .withName("WarmpupshooterAutoTrench");
        aimAtHub = () ->
            new AimDriving(driveBase, driveController, FieldGeometry::angleToHub)
                .withName("Aim At Hub");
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
        Test = () -> 

        // new openHood(hood, () -> 9999)
        // new kickerOn(kicker)
        // new transferOn(transfer)
            new flyWheelCommand(flywheel, () -> 3)
                .alongWith(new transferOn(transfer))
                .alongWith(new kickerOn(kicker))
                .alongWith(new RollerCommands(rollers))
                .withName("test");
        }

    public static void configureNamedCommands() {
        NamedCommands.registerCommand("shoot to hub", shootWhenReady.get().withTimeout(6));
        NamedCommands.registerCommand("aim to hub", aimAtHub.get().withTimeout(0.5));
        NamedCommands.registerCommand("open intake", extendIntake.get().withTimeout(0.6));
        NamedCommands.registerCommand("intake", intakeWithSlowDrive.get());
        NamedCommands.registerCommand("eject", outtake.get().withTimeout(1));
        NamedCommands.registerCommand("warm up shooter bump", warmpupshooterAutoBump.get());
        NamedCommands.registerCommand("warm up shooter trench", warmpupshooterAutoTrench.get());
        NamedCommands.registerCommand("start rollers", startRollers.get());
        NamedCommands.registerCommand("stop rollers", stopRollers.get());
    }

    // #endregion

    // #region Bindings
    public static void configureMechanismBindings() {
        driveController.L1().whileTrue(intakeWithSlowDrive.get());
        // driveController.L1().whileTrue(new slightlyOpenAndCloseIntake(rackAndPinion));
        // driveController.L2().whileTrue(pass.get());


        // Hold R1: spin up, set the hood and aim right away; feed and cycle the intake only once ready to shoot.
        // Cycling is skipped while cyclingBlocked (set by square), so the intake stays in even if
        // readyToShoot flickers off and on again while R1 is held.
        driveController.R1().whileTrue(shoot.get());
        Trigger r1Ready = driveController.R1().and(ShotReadiness::readyToShoot);
        r1Ready.whileTrue(feed.get());
        r1Ready.and(() -> !cyclingBlocked).whileTrue(cycleIntakeWhileShooting.get());


        // Hold cross = manual shot (fixed distance, the driver aims).
        // The flywheel and hood start right away; feeding (and intake cycling) starts after cross has been
        // held for MANUAL_SHOT_SPINUP_SECONDS instead of waiting for the flywheel RPM.
        // It doesn't check the pose or the robot angle, so it works even when the pose is wrong.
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
        // driveController.R3().onTrue(toggleHood.get());
        // Square: if the intake is cycling, stop cycling and pull the intake in.
        // Otherwise toggle: pull it in if it's out, push it out if it's in.
        // If it's pulling the intake in while R1 or cross is held, block cycling until both are released
        // so the cycle can't start again and push the intake back out.
        driveController.square().onTrue(
        Commands.runOnce(() -> {
        boolean shootingHeld = driveController.getHID().getR1Button() || driveController.getHID().getCrossButton();
        if (isCyclingIntake) {
        retractAfterCycling = true;
        stopCyclingRequested = true;
        if (shootingHeld) cyclingBlocked = true;
        }
        else {
        if (shootingHeld && !rackAndPinion.isClosed()) cyclingBlocked = true;
        CommandScheduler.getInstance().schedule(toggleIntake.get());
        }
        })
        );


        // new Trigger(() -> rackAndPinion.isJammed() && intakeExtended)
        // .onTrue(retractIntake.get());

        // new Trigger(() -> ((HubTracker.isActive(Robot.isRedAlliance ? Alliance.Red :
        // Alliance.Blue)) && !isShooting))
        // .whileTrue(warmpupshooterMin.get());
        // new Trigger(() ->(DashboardPublisher.getPreWarm() && !isShooting))
        // .whileTrue(warmpupshooterMin.get());
        // driveController.R1().whileTrue(Test.get());

    }

    public static void configureDriveBindings() {
        new Trigger(RobotState::isTeleop).and(RobotState::isEnabled).whileTrue(
                new StartEndCommand(() -> driveBase.setDefaultCommand(new DriveCommand(driveBase, driveController)),
                        driveBase::removeDefaultCommand)
                        .ignoringDisable(true));

        driveController.PS().onTrue(driveBase.resetOnlyDirection());   
        driveController.circle().whileTrue(new RunCommand(() -> driveBase.setStatesX(), driveBase));     

        driveController.povRight().whileTrue(new MinorAdjust(driveBase,
        AdjustmentDirection.RIGHT));
        driveController.povLeft().whileTrue(new MinorAdjust(driveBase,
        AdjustmentDirection.LEFT));
        driveController.povUp().whileTrue(new MinorAdjust(driveBase,
        AdjustmentDirection.FORWARD));
        driveController.povDown().whileTrue(new MinorAdjust(driveBase,
        AdjustmentDirection.BACKWARDS));
        driveController.povUpLeft().whileTrue(new MinorAdjust(driveBase,
        AdjustmentDirection.FRONT_LEFT));
        driveController.povUpRight().whileTrue(new MinorAdjust(driveBase,
        AdjustmentDirection.FRONT_RIGHT));
        driveController.povDownLeft().whileTrue(new MinorAdjust(driveBase,
        AdjustmentDirection.BACK_LEFT));
        driveController.povDownRight().whileTrue(new MinorAdjust(driveBase,
        AdjustmentDirection.BACK_RIGHT));
    }

    // #endregion
    // #region Aiming
    /**
     * The aiming part of shoot / pass. With vision on, the robot turns to the shooting angle (AimDriving).
     * With vision off (VisionConstants.VISION_ENABLED = false) the pose isn't known, so it doesn't aim at all:
     * this command doesn't take the drivebase, and the normal drive command keeps running.
     */
    private static Command aimWhileShooting() {
        if (!VisionConstants.VISION_ENABLED) {
            return Commands.none();
        }
        return new AimDriving(driveBase, driveController, FieldGeometry::getShootingAngle);
    }
    // #endregion

    // #region Tuning
    public static Command getTuningCommand() {
        return Commands.parallel(
                hood.tuningCommand(),
                flywheel.tuningCommand(),
                kicker.tuningCommand(),
                transfer.tuningCommand(),
                rackAndPinion.tuningCommand(),
                rollers.tuningCommand()).withName("Tuning Mode");
    }
    // #endregion

    // #region Trench Paths
    public static void configureTrenchPaths() {
        try {
            upLeftTrenchPath = PathPlannerPath.fromPathFile("UpLeft");
            upRightTrenchPath = PathPlannerPath.fromPathFile("UpRight");
        } catch (IOException | ParseException | FileVersionException e) {
            DriverStation.reportError("Error loading trench path", e.getStackTrace());
            upLeftTrenchPath = PathPlannerPath.fromPathPoints(new ArrayList<>(),
                    PathConstraints.unlimitedConstraints(12.0), new GoalEndState(0, Rotation2d.kZero));
            upRightTrenchPath = PathPlannerPath.fromPathPoints(new ArrayList<>(),
                    PathConstraints.unlimitedConstraints(12.0), new GoalEndState(0, Rotation2d.kZero));
        }
    }

    public static Command passTrench() {
        Pose2d pose = driveBase.getPose();
        PathPlannerPath targetPath;

        if (Robot.isRedAlliance)
            pose = FlippingUtil.flipFieldPose(driveBase.getPose());
        Logger.recordOutput("Trench/Flipped Pose", pose);

        PathPlannerPath path = pose.getX() <= 4.5 ? upLeftTrenchPath : upRightTrenchPath;
        targetPath = pose.getY() >= 4 ? path : path.mirrorPath();
        Logger.recordOutput("Trench/Trench Path", targetPath.getPathPoses().toArray(new Pose2d[0]));

        PathPlannerPath flippedTargetPath = Robot.isRedAlliance ? targetPath.flipPath() : targetPath;
        Logger.recordOutput("Trench/Flipped Trench Path", flippedTargetPath.getPathPoses().toArray(new Pose2d[0]));

        return driveBase.pathFindToPathAndFollow(targetPath);
    }
    // #endregion
}