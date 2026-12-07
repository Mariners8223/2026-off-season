// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.List;

import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

import com.ctre.phoenix6.SignalLogger;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.net.WebServer;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.util.AutoSelector;
import frc.robot.util.DashboardPublisher;
import frc.util.Elastic;

/** The robot program: sets up AdvantageKit logging, creates RobotContainer and runs the mode hooks. */
public class Robot extends LoggedRobot {
    /** Updated while disabled and at the start of auto and teleop. */
    public static boolean isRedAlliance = false;

    /** The "Field" widget on the dashboard. */
    private static final Field2d field = new Field2d();

    private Command autonomousCommand;

    /**
     * Sets up logging (real robot: log file + NetworkTables; simulation: NetworkTables; replay: reads a log file and
     * writes a "_sim" log), then creates RobotContainer and the dashboard widgets.
     */
    public Robot() {
        Logger.recordMetadata("ProjectName", "BASE");

        if (isReal()) {
            Logger.addDataReceiver(new WPILOGWriter());
            Logger.addDataReceiver(new NT4Publisher());

        } else if (Constants.ROBOT_TYPE != Constants.RobotType.REPLAY) {
            Logger.addDataReceiver(new NT4Publisher()); // plain simulation: publish to NetworkTables for AdvantageScope
        } else {
            setUseTiming(false);
            String logPath = LogFileUtil.findReplayLog();
            Logger.setReplaySource(new WPILOGReader(logPath));
            Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        }

        SignalLogger.enableAutoLogging(false);
        DataLogManager.stop();

        updateAlliance();

        Logger.start();
        new RobotContainer();

        PathPlannerLogging.setLogTargetPoseCallback(pose -> Logger.recordOutput("Pathplanner/Current Path Target", pose));
        PathPlannerLogging.setLogActivePathCallback(
                path -> Logger.recordOutput("Pathplanner/Current Path", path.toArray(new Pose2d[0])));

        SmartDashboard.putData("Field", field);
        SmartDashboard.putData("Command Scheduler", CommandScheduler.getInstance());

        Elastic.selectTab(1);
    }

    /** Reads the alliance from the Driver Station into {@link #isRedAlliance} (blue if unknown). */
    private static void updateAlliance() {
        isRedAlliance = DriverStation.getAlliance().isPresent()
                && DriverStation.getAlliance().get() == DriverStation.Alliance.Red;
    }

    /**
     * Removes an object (e.g. a path preview) from the field widget.
     *
     * @param name the object name
     */
    public static void clearObjectPoseField(String name) {
        field.getObject(name).setPoses();
    }

    /**
     * Draws a path on the field widget.
     *
     * @param name  the object name
     * @param poses the path poses
     */
    public static void setTrajectoryField(String name, List<Pose2d> poses) {
        field.getObject(name).setPoses(poses);
    }

    /**
     * Moves the robot on the field widget.
     *
     * @param pose the robot pose
     */
    public static void setRobotPoseOnField(Pose2d pose) {
        field.setRobotPose(pose);
    }

    /** Serves the deploy folder on port 5800 (Elastic downloads its layout from there). */
    @Override
    public void robotInit() {
        WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
    }

    /** Runs the command scheduler and updates the dashboard. */
    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();

        DashboardPublisher.pollAlerts();
        DashboardPublisher.update();
    }

    /** Keeps the alliance up to date. */
    @Override
    public void disabledPeriodic() {
        updateAlliance();
    }

    /** Selects the auto tab and starts the chosen auto. */
    @Override
    public void autonomousInit() {
        Elastic.selectTab(1);
        updateAlliance();

        autonomousCommand = AutoSelector.getAuto();
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    /**
     * Switches the dashboard back to the teleop tab and stops the flywheel, in case the auto's "warm up shooter" left it
     * spinning (it would otherwise spin back up when teleop is enabled).
     */
    @Override
    public void autonomousExit() {
        Elastic.selectTab(0);
        RobotContainer.flywheel.stop();
    }

    /** Clears the auto path preview and cancels the auto. */
    @Override
    public void teleopInit() {
        updateAlliance();
        clearObjectPoseField("AutoPath");
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

    /** Cancels every running command. */
    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }
}
