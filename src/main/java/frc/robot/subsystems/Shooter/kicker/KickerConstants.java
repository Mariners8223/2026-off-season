package frc.robot.subsystems.Shooter.kicker;

import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.MarinersController.MarinersSparkBase.MotorType;
import frc.util.PIDFGains;

/** Kicker hardware (two Spark Flex motors, the front one follows the back one) and output. */
public final class KickerConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.RIO;
    public static final MotorType MOTOR_TYPE = MotorType.SPARK_FLEX;
    public static final int LEAD_MOTOR_ID = 21;
    public static final int FOLLOWER_MOTOR_ID = 22;
    public static final boolean IS_LEAD_INVERTED = true;
    public static final boolean IS_FOLLOWER_INVERTED_FROM_LEAD = true;

    // Spark Flex: CURRENT_LIMIT is the normal (smart) limit, CURRENT_THRESHOLD the emergency cutoff. The cutoff must
    // be higher.
    public static final int CURRENT_LIMIT = 60;
    public static final int CURRENT_THRESHOLD = 80;

    /** Kicker output while feeding (KickerOn). */
    public static final double DUTY_CYCLE = 0.8;

    /** Velocity PID. All zero, so {@link KickerSubsystem#stop()} (0 RPS) outputs 0 V. */
    public static final double KP = 0;
    public static final PIDFGains PID = new PIDFGains(KP, 0, 0, 0);

    private KickerConstants() {}
}
