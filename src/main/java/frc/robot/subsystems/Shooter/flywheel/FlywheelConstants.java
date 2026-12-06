package frc.robot.subsystems.Shooter.flywheel;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.PIDFGains;

/** Flywheel hardware and gains, plus the shot table (distance to the hub → hood opening and flywheel RPM). */
public final class FlywheelConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.RIO;
    public static final int LEAD_MOTOR_ID = 19;
    public static final int FOLLOWER_MOTOR_ID = 20;
    public static final boolean IS_INVERTED = false;
    public static final boolean IS_FOLLOWER_INVERTED_FROM_LEAD = true;

    public static final double GEAR_RATIO = 1;
    public static final int CURRENT_LIMIT = 80;
    public static final int CURRENT_THRESHOLD = 100;

    // Gains in volts per rotation per second (and per rotation per second squared for KA).
    public static final double KS = 0.03245;
    // SysId gave 0.1132, but the flywheel then settled at about 2800 RPM when asked for 3000. 0.133 is what that
    // test needed.
    public static final double KV = 0.133;
    public static final double KA = 0.0070555;
    public static final double KP = 0.16443;
    public static final double KI = 0.1;
    /**
     * The I term only adds up error while the speed is within this many rotations per second (300 RPM) of the target,
     * so it removes the last bit of steady error without winding up during spin-up. With 0 it never adds up at all.
     */
    public static final double I_ZONE_RPS = 5;

    /** kF is 0: the feedforward is calculated every loop from {@link #FEEDFORWARD} and sent with the setpoint. */
    public static final PIDFGains PID = new PIDFGains(KP, KI, 0, 0, 0, I_ZONE_RPS);
    public static final SimpleMotorFeedforward FEEDFORWARD = new SimpleMotorFeedforward(KS, KV, KA);

    /** The flywheel is "at speed" within this many RPM of the target. */
    public static final double RPM_TOLERANCE = 20;

    /**
     * Teleop idle speed (RPM): between shots the flywheel holds this instead of stopping, so a shot spins up from here
     * rather than from 0 (faster, and a smaller current spike). Editable live as the "Shooter/Flywheel Idle RPM"
     * tunable; 0 turns idling off.
     */
    public static final double IDLE_RPM = 2000;

    /** Each row: distance to the hub (meters), hood opening (0 = closed, 1 = fully open), flywheel RPM. */
    private static final double[][] SHOT_TABLE = {
            {3, 0.000, 2700},
            {3.65, 0.000, 2950},
            {4.2, 0.000, 3170},
            {5, 0.000, 3420},
    };

    private static final InterpolatingDoubleTreeMap DISTANCE_TO_HOOD_PERCENT = new InterpolatingDoubleTreeMap();
    private static final InterpolatingDoubleTreeMap DISTANCE_TO_RPM = new InterpolatingDoubleTreeMap();

    static {
        for (double[] row : SHOT_TABLE) {
            DISTANCE_TO_HOOD_PERCENT.put(row[0], row[1]);
            DISTANCE_TO_RPM.put(row[0], row[2]);
        }
    }

    private FlywheelConstants() {}

    /**
     * Looks up how far to open the hood for a shot (interpolated between table rows, clamped at the ends).
     *
     * @param distanceToHub distance from the robot to the hub (meters)
     * @return the hood opening, 0 (closed) to 1 (fully open)
     */
    public static double getHoodPercent(double distanceToHub) {
        return DISTANCE_TO_HOOD_PERCENT.get(distanceToHub);
    }

    /**
     * Looks up the flywheel speed for a shot (interpolated between table rows, clamped at the ends).
     *
     * @param distanceToHub distance from the robot to the hub (meters)
     * @return the flywheel speed (RPM)
     */
    public static double getRPM(double distanceToHub) {
        return DISTANCE_TO_RPM.get(distanceToHub);
    }
}
