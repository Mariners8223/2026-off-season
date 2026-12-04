package frc.robot.util;

import static edu.wpi.first.units.Units.Second;

import org.littletonrobotics.conduit.ConduitApi;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.util.HubTracker;

/**
 * Everything the robot shows on the dashboard (Elastic / SmartDashboard): the values updated every loop,
 * the controller and brownout alerts, and the "preWarm?" chooser.
 */
public final class DashboardPublisher {
    private DashboardPublisher() {}

    private static final Alert controllerDisconnected = new Alert("Drive Controller Disconnect", AlertType.kError);
    private static final Alert brownoutBattery = new Alert("BROWNOUT", AlertType.kError);

    private static LoggedDashboardChooser<String> preWarm;

    /**
     * Manual shot settings, editable on the dashboard. Read by RobotContainer.manualShoot.
     * Top-level keys (no "/" in the name): the classic SmartDashboard app hides plain numbers inside sub-folders.
     */
    private static final LoggedNetworkNumber manualHoodPercent =
            new LoggedNetworkNumber("/SmartDashboard/Manual Hood Percent", 0.0);
    private static final LoggedNetworkNumber manualFlywheelRPM =
            new LoggedNetworkNumber("/SmartDashboard/Manual Flywheel RPM", 2000.0);

    /** Hood opening for the manual shot: 0 (closed) to 1 (fully open). */
    public static double getManualHoodPercent() {
        return manualHoodPercent.get();
    }

    /** Flywheel RPM for the manual shot. */
    public static double getManualFlywheelRPM() {
        return manualFlywheelRPM.get();
    }

    /** Builds the "preWarm?" chooser. Call once from RobotContainer. */
    public static void configure() {
        preWarm = new LoggedDashboardChooser<>("preWarm?");
        preWarm.addDefaultOption("OFF", "OFF");
        preWarm.addOption("ON", "ON");
        SmartDashboard.putData("preWarm?", preWarm.getSendableChooser());
    }

    /** True when "preWarm?" is set to ON on the dashboard. */
    public static boolean getPreWarm() {
        return preWarm != null && "ON".equals(preWarm.get());
    }

    /** Updates the controller-disconnected and brownout alerts. Call every loop. */
    public static void pollAlerts() {
        controllerDisconnected.set(!RobotContainer.driveController.isConnected());
        brownoutBattery.set(RobotController.isBrownedOut());
    }

    /** Publishes the dashboard values. Call every loop. */
    public static void update() {
        Alliance alliance = Robot.isRedAlliance ? Alliance.Red : Alliance.Blue;
        SmartDashboard.putNumber("Battery Voltage", RobotController.getBatteryVoltage());
        SmartDashboard.putNumber("Robot Velocity", RobotContainer.driveBase.getVelocity());
        SmartDashboard.putNumber("Match Time", Timer.getMatchTime());
        SmartDashboard.putNumber("PDH Voltage", ConduitApi.getInstance().getPDPVoltage());

        SmartDashboard.putBoolean("Is Hub Active", HubTracker.isActive(alliance));
        SmartDashboard.putNumber("Time left in Shift",
                Math.floor(HubTracker.timeRemainingInCurrentShift().orElseGet(() -> Second.zero()).in(Second) * 100)
                        / 100);
        SmartDashboard.putString("Current Shift",
                HubTracker.getCurrentShift().orElseGet(() -> HubTracker.Shift.AUTO).toString());

        SmartDashboard.putNumber("Fuel Approximation", RobotContainer.fuelApproximation);
        SmartDashboard.putNumber("Distance to Hub", FieldGeometry.distanceFromHub());
        SmartDashboard.putBoolean("In Alliance Zone", FieldGeometry.inAllianceZone());
        SmartDashboard.putBoolean("Ready To Shoot", ShotReadiness.readyToShoot());
        SmartDashboard.putBoolean("Vision Enabled", RobotContainer.vision.isEnabled());
        SmartDashboard.putBoolean("Pose Confident", RobotContainer.vision.isPoseConfident());
        SmartDashboard.putString("intakeState", RobotContainer.rackAndPinion.rackAndPinionState().name());
    }
}
