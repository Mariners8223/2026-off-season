package frc.robot.subsystems.Shooter.kicker;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import frc.util.PIDFGains;
import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.MarinersController.MarinersSparkBase.MotorType;

public class kickerConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.RIO;
    public static final MotorType MOTOR_TYPE = MotorType.SPARK_FLEX;
    public static final double GEAR_RATIO = 0.4;
    // Spark Flex: CURRENT_LIMIT = normal (smart) limit, CURRENT_THRESHOLD = emergency cutoff. The cutoff must be higher.
    public static final int LEAD_MOTOR_CURRENT_LIMIT = 60;
    public static final int LEAD_MOTOR_CURRENT_THRESHOLD = 80;
    public static final int LEAD_MOTOR_ID = 21;
    public static final int FOLLOW_MOTOR_ID = 22;
    public static final boolean LEAD_MOTOR_IS_INVERTED = true;
    public static final boolean FOLLOW_MOTOR_INVERTED_FROM_LEAD = true;
    public static final double KICKER_EJECT_SPEED = -0.8;
    public static final double RPM = 3000;
    public static final double DUTY_CYCLE = 0.8; // used by kickerOn
    public static final double KS = 0;
    public static final double KV = 0;
    public static final double KP = 0;
    public static final PIDFGains PIDFGains = new PIDFGains(KP,0,0,0);
    public static final SimpleMotorFeedforward feedforward = new SimpleMotorFeedforward(KS, KV);
    public static final double RPM_TRESHOLD = 50;

}