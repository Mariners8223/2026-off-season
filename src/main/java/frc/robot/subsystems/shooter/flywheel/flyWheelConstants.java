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
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.RIO;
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
    public static final double KP = 0.16443;
    public static final double A_MAX = (12 - KS) / KA;
    public static final PIDFGains PID = new PIDFGains(KP, 0, 0, 0); // F = 0: feedforward is sent every loop //?
    public static final double RPM_TOLERANCE = 20;
    public static final double CURRENT_WHEN_SHOOTING = 60; //test
    public static final SimpleMotorFeedforward feedforward = new SimpleMotorFeedforward(KS, KV, KA);
    public static double getCurrent(MarinersTalonFX motor) {
        return Math.abs(motor.getMotor().getStatorCurrent().getValueAsDouble());
    }

    private static final double[][] SHOT_TABLE = {//DISTANCE, HOOD ANGLE, RPM
        {1.8, 0.000, 1000},
        {2.3, 0.180, 1000},
        {2.8, 0.360, 1000},
        {3.3, 0.540, 1000},
        {3.8, 0.720, 1000},
        {4.3, 0.900, 1000},
        {4.8, 1.000, 1000},
        {5.3, 1.000, 1000},
        {5.8, 1.000, 1000},
        {6.3, 1.000, 4400},
        {6.8, 1.000, 4500},
        {7.2, 1.000, 4600},
        {7.8, 1.000, 4700},
        {8.2, 1.000, 4800},
        {8.8, 1.000, 4900},
        {9.2, 1.000, 5000},
        {9.8, 1.000, 5100},
        {10.3, 1.000, 5200},
        {10.8, 1.000, 5300},
        {11.3, 1.000, 5400},
        {11.8, 1.000, 5500},
        {12.3, 1.000, 6000},
        {12.8, 1.000, 6000},
        {13.3, 1.000, 6000},
        {13.8, 1.000, 6000},
        {14.3, 1.000, 6000},
        {14.8, 1.000, 6000},
        {15.3, 1.000, 6000},
        {15.8, 1.000, 6000},
        {16.3, 1.000, 6000},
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