package frc.robot.util;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Vision.VisionConstants;

/** Decides whether the robot is ready to feed balls into the shooter. */
public final class ShotReadiness {
    private ShotReadiness() {}

    private static final Debouncer readyToShootDebouncer = new Debouncer(0.1, DebounceType.kRising);

    /**
     * Checks that the robot is aimed, the pose is trusted (always in auto) and the hood and flywheel are ready, and
     * logs each part under "Shooter/Ready/". The kicker isn't checked: it runs at a fixed duty cycle. With vision off
     * the robot doesn't aim (see RobotContainer.aimWhileShooting), so the aim check is skipped.
     * <p>
     * Called from several places (DashboardPublisher every loop, the R1 trigger, shootWhenReady, the auto shot
     * "shoot to hub"); they all share one debouncer.
     *
     * @return true once everything has been ready for 0.1 s
     */
    public static boolean readyToShoot() {
        double aimErrorDeg = Math.toDegrees(MathUtil.angleModulus(
                FieldGeometry.getShootingAngle() - RobotContainer.driveBase.getHeading().getRadians()));
        boolean aimed = !VisionConstants.VISION_ENABLED || Math.abs(aimErrorDeg) < Constants.SHOOTING_ANGLE_TOLERANCE_DEG;
        boolean poseOk = DriverStation.isAutonomous() || RobotContainer.vision.isPoseConfident();
        boolean hoodReady = RobotContainer.hood.atAngle();
        boolean flywheelReady = RobotContainer.flywheel.atSpeed();

        Logger.recordOutput("Shooter/Aim Error deg", aimErrorDeg);
        Logger.recordOutput("Shooter/Ready/Aimed", aimed);
        Logger.recordOutput("Shooter/Ready/Pose OK", poseOk);
        Logger.recordOutput("Shooter/Ready/Hood", hoodReady);
        Logger.recordOutput("Shooter/Ready/Flywheel", flywheelReady);

        return readyToShootDebouncer.calculate(aimed && poseOk && hoodReady && flywheelReady);
    }
}
