package frc.robot.subsystems.Shooter.flywheel;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.util.Units;
import frc.robot.Robot;
import frc.util.PIDFGains;
import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.MarinersController.MarinersTalonFX;

public class flyWheelConstants {
    // MOTOR = the velocity loop runs on the Talon at 1 kHz (RIO ran it at 50 Hz with CAN lag, so it recovered slowly after each ball)
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.MOTOR;
    public static final Translation2d ROBOT_TO_SHOOTER = new Translation2d(0.0, 0.0);
    public static final int MOTOR_ID = 19;  
    public static final int SEC_MOTOR_ID = 20;  
    public static final boolean IS_INVERTED = false;
    public static final boolean IS_FOLLOWER_INVERTED_FROM_LEAD = true; 

    public static final double GEAR_RATIO = 1; 
    public static final int CURRENT_LIMIT = 80;
    public static final int CURRENT_THRESHOLD = 100;


    public static final double KS = 0.03245; 
    public static final double KV = 0.1132;
    public static final double KA = 0.0070555;
    public static final double A_MAX = (12 - KS) / KA;
    // Talon kP = 0.3 V per rps of error. Written x12 because MarinersTalonFX.setPIDFMotor divides by 12.
    public static final double TALON_KP_VOLTS_PER_RPS = 0.3;
    public static final PIDFGains PID = new PIDFGains(
        TALON_KP_VOLTS_PER_RPS * 12,
        0,
        0,
        0
    );
    /** atSpeed() window. Feeding only starts when the flywheel is this close to the target. */
    public static final double RPM_TOLERANCE = 200;
    /** While feeding, pause the kicker if RPM drops more than this fraction below the target (0.10 = below 90%). */
    public static final double FEED_DROP_FRACTION = 0.10;
    public static final double CURRENT_WHEN_SHOOTING = 60; //test
    public static final SimpleMotorFeedforward feedforward = new SimpleMotorFeedforward(KS, KV, KA);
    public static double getCurrent(MarinersTalonFX motor) {
        return Math.abs(motor.getMotor().getStatorCurrent().getValueAsDouble());
    }

    private static final double[][] SHOT_TABLE = {//DISTANCE, HOOD ANGLE, RPM
        {1.8, 0., 1000},
        {2.3, 0, 1500},
        {2.8, 0, 2000},
        {3.3, 0, 2500},
        {3.8, 0, 3000},
        {4.3, 0, 3500},
        {4.8, 0, 4000},
        {5.3, 0, 4500},
        {5.8, 0,  6000},
    };

    private static final InterpolatingDoubleTreeMap DISTANCE_TO_HOOD_PERCENT = new InterpolatingDoubleTreeMap();
    private static final InterpolatingDoubleTreeMap DISTANCE_TO_RPM = new InterpolatingDoubleTreeMap();
    static {
        for (int i = 0; i < SHOT_TABLE.length; i++) {
            DISTANCE_TO_HOOD_PERCENT.put(SHOT_TABLE[i][0], SHOT_TABLE[i][1]);
            DISTANCE_TO_RPM.put(SHOT_TABLE[i][0], SHOT_TABLE[i][2]);
        }
    }
    public static double getHoodPercent(double distanceToHub) {
        return DISTANCE_TO_HOOD_PERCENT.get(distanceToHub);
    }

    public static double getRPM(double distanceToHub) {
        return DISTANCE_TO_RPM.get(distanceToHub);
    }

    public static final Translation2d BLUE_HUB_CENTER = new Translation2d(Units.inchesToMeters(182.107), Units.inchesToMeters(158.844));
    public static final Translation2d RED_HUB_CENTER = new Translation2d(Units.inchesToMeters(469.115), Units.inchesToMeters(158.844));

    public static Translation2d getHubCenter() {
        return Robot.isRedAlliance ? RED_HUB_CENTER : BLUE_HUB_CENTER;
    }
}