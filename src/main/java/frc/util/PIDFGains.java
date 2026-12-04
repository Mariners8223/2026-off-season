package frc.util;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.controller.PIDController;

/**
 * An immutable set of PID gains plus a constant feedforward (kF), a tolerance and an integrator zone.
 * Used to configure {@link frc.util.MarinersController.MarinersController} motors and WPILib / PathPlanner
 * PID controllers from one place.
 */
public class PIDFGains {
    /** Loop period (seconds) given to the PID controllers this class creates. */
    private static final double PERIOD_SECONDS = 0.02;

    private final double kP;
    private final double kI;
    private final double kD;
    private final double kF;
    private final double tolerance;
    private final double iZone;

    /**
     * Creates gains with every value set.
     *
     * @param kP        proportional gain
     * @param kI        integral gain
     * @param kD        derivative gain
     * @param kF        constant feedforward (output units per setpoint unit, multiplied by the setpoint)
     * @param tolerance the error under which the controller counts as "at setpoint"
     * @param iZone     the error above which the integral term is reset (0 = never accumulate)
     */
    public PIDFGains(double kP, double kI, double kD, double kF, double tolerance, double iZone) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        this.tolerance = tolerance;
        this.iZone = iZone;
    }

    /**
     * Creates PID-only gains: kF = 0, iZone = 0 and an infinite tolerance (the controller is always "at setpoint").
     *
     * @param kP proportional gain
     * @param kI integral gain
     * @param kD derivative gain
     */
    public PIDFGains(double kP, double kI, double kD) {
        this(kP, kI, kD, 0, Double.POSITIVE_INFINITY, 0);
    }

    /**
     * Creates gains with a feedforward: tolerance = 0 and iZone = 0.
     *
     * @param kP proportional gain
     * @param kI integral gain
     * @param kD derivative gain
     * @param kF constant feedforward (output units per setpoint unit, multiplied by the setpoint)
     */
    public PIDFGains(double kP, double kI, double kD, double kF) {
        this(kP, kI, kD, kF, 0, 0);
    }

    /**
     * Gets the integrator zone.
     *
     * @return the error above which the integral term is reset
     */
    public double getIZone() {
        return iZone;
    }

    /**
     * Gets the proportional gain.
     *
     * @return kP
     */
    public double getP() {
        return kP;
    }

    /**
     * Gets the integral gain.
     *
     * @return kI
     */
    public double getI() {
        return kI;
    }

    /**
     * Gets the derivative gain.
     *
     * @return kD
     */
    public double getD() {
        return kD;
    }

    /**
     * Gets the constant feedforward.
     *
     * @return kF
     */
    public double getF() {
        return kF;
    }

    /**
     * Converts these gains to PathPlanner's format (kF, tolerance and iZone are not used; the I-zone is infinite).
     *
     * @return a new PathPlanner {@link PIDConstants}
     */
    public PIDConstants createPIDConstants() {
        return new PIDConstants(kP, kI, kD, Double.POSITIVE_INFINITY);
    }

    /**
     * Creates a WPILib PID controller with these gains, tolerance and iZone, running every 0.02 s.
     *
     * @return a new {@link PIDController}
     */
    public PIDController createPIDController() {
        PIDController controller = new PIDController(kP, kI, kD, PERIOD_SECONDS);
        controller.setTolerance(tolerance);
        controller.setIZone(iZone);
        return controller;
    }
}
