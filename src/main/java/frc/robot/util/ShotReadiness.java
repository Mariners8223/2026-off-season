package frc.robot.util;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Shooter.flywheel.flyWheelConstants;
import frc.robot.subsystems.Vision.VisionConstants;

/** Checks for whether the robot is ready to feed balls into the shooter. */
public final class ShotReadiness {
    private ShotReadiness() {}

    private static final Debouncer readyToShootDebouncer = new Debouncer(0.1, DebounceType.kRising);
    private static final Debouncer manualReadyToShootDebouncer = new Debouncer(0.1, DebounceType.kRising);
    private static final Debouncer currentJumpsInFlywheel = new Debouncer(0.6, DebounceType.kRising);

    /**
     * Aimed at the target, pose trusted, hood and flywheel ready (held for 0.1 s). Logs each part.
     * The kicker isn't checked: it runs at a fixed duty cycle, so it has no speed target to reach.
     * With vision off the robot doesn't aim (see RobotContainer.aimWhileShooting()), so the aim check is skipped.
     */
    public static boolean readyToShoot() {

        double aimErrorDeg = Math
                .toDegrees(MathUtil.angleModulus(FieldGeometry.getShootingAngle() - RobotContainer.driveBase.getHeading().getRadians()));
        boolean aimed = !VisionConstants.VISION_ENABLED || Math.abs(aimErrorDeg) < Constants.SHOOTING_ANGLE_TOLERANCE;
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

    /** Hood and flywheel ready, ignoring aim and pose (for the manual shot). */
    public static boolean manualReadyToShoot() {
        return manualReadyToShootDebouncer.calculate(RobotContainer.hood.atAngle() && RobotContainer.flywheel.atSpeed());
    }

    /** True when the flywheel current has stayed high for a while, meaning balls are going through. */
    public static Boolean areBallsGoingIntoShooter() {
        return currentJumpsInFlywheel.calculate(RobotContainer.flywheel.getCurrent() > flyWheelConstants.CURRENT_WHEN_SHOOTING);
    }
}
