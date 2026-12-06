package frc.robot.util;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Vision.VisionConstants;

/** Decides whether the robot is ready to feed balls into the shooter. */
public final class ShotReadiness {
    private ShotReadiness() {}

    /** Everything must have been ready this long before it counts. */
    private static final double READY_DEBOUNCE_SECONDS = 0.1;

    private static final Debouncer readyToShootDebouncer = new Debouncer(READY_DEBOUNCE_SECONDS, DebounceType.kRising);

    /**
     * Checks that the robot is aimed, the pose is trusted (always in auto) and the hood and flywheel are ready, and
     * logs each part under "Shooter/Ready/". The kicker isn't checked: it runs at a fixed duty cycle. With vision off
     * the robot doesn't aim (see RobotContainer.aimWhileShooting), so the aim check is skipped.
     * <p>
     * Called from several places (DashboardPublisher every loop, the R1 trigger, shootWhenReady); they all share
     * one debouncer.
     *
     * @return true once everything has been ready for 0.1 s
     */
    public static boolean readyToShoot() {
        return readyToShootDebouncer.calculate(isReady(FieldGeometry.getShootingAngle(), VisionConstants.VISION_ENABLED,
                true, "Shooter/Aim Error deg", "Shooter/Ready/"));
    }

    /**
     * Builds a command that ends once a shot has been ready for 0.1 s: aimed at aimAngleRad (if checkAim), the pose
     * trusted (if checkPose; always in auto), and the hood and flywheel at their targets. Each run starts a fresh
     * debounce (readyToShoot()'s debouncer is shared with the dashboard, which checks a different angle). Logs each
     * part under "Shooter/Shot Ready/" while it runs.
     *
     * @param aimAngleRad the heading the robot must face (field, radians), read every loop
     * @param checkAim    false to skip the aim check (when the shot doesn't aim)
     * @param checkPose   false to skip the pose check (when the shot depends only on the heading, not the position)
     * @return the command
     */
    public static Command waitUntilReady(DoubleSupplier aimAngleRad, boolean checkAim, boolean checkPose) {
        Debouncer debouncer = new Debouncer(READY_DEBOUNCE_SECONDS, DebounceType.kRising);
        return Commands.sequence(
                // Restarts the debounce: it would otherwise still count the time since the end of the last shot.
                Commands.runOnce(() -> debouncer.calculate(false)),
                Commands.waitUntil(() -> debouncer.calculate(isReady(aimAngleRad.getAsDouble(), checkAim, checkPose,
                        "Shooter/Shot Ready/Aim Error deg", "Shooter/Shot Ready/"))));
    }

    /**
     * Checks, without debouncing, whether a shot can be fed now, and logs the aim error and each part.
     *
     * @param aimAngleRad    the heading the robot must face (field, radians)
     * @param checkAim       false to treat the robot as aimed
     * @param checkPose      false to treat the pose as trusted
     * @param aimErrorKey    the log key for the aim error (degrees)
     * @param readyKeyPrefix the log key prefix for each part ("Aimed", "Pose OK", "Hood", "Flywheel")
     * @return true if everything is ready
     */
    private static boolean isReady(double aimAngleRad, boolean checkAim, boolean checkPose, String aimErrorKey,
                                   String readyKeyPrefix) {
        double aimErrorDeg = Math.toDegrees(MathUtil.angleModulus(
                aimAngleRad - RobotContainer.driveBase.getHeading().getRadians()));
        boolean aimed = !checkAim || Math.abs(aimErrorDeg) < Constants.SHOOTING_ANGLE_TOLERANCE_DEG;
        boolean poseOk = !checkPose || DriverStation.isAutonomous() || RobotContainer.vision.isPoseConfident();
        boolean hoodReady = RobotContainer.hood.atAngle();
        boolean flywheelReady = RobotContainer.flywheel.atSpeed();

        Logger.recordOutput(aimErrorKey, aimErrorDeg);
        Logger.recordOutput(readyKeyPrefix + "Aimed", aimed);
        Logger.recordOutput(readyKeyPrefix + "Pose OK", poseOk);
        Logger.recordOutput(readyKeyPrefix + "Hood", hoodReady);
        Logger.recordOutput(readyKeyPrefix + "Flywheel", flywheelReady);

        return aimed && poseOk && hoodReady && flywheelReady;
    }
}
