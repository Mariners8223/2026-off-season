package frc.robot.subsystems.Shooter.hood;

import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.PIDFGains;

/** Hood hardware, gains, travel and homing settings. Hood positions are in hood rotations (after the gear ratio). */
public final class HoodConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.RIO;
    public static final int MOTOR_ID = 18; // TODO: real CAN ID
    public static final int CURRENT_LIMIT = 100;
    public static final int CURRENT_THRESHOLD = 80;
    public static final boolean IS_INVERTED = false;

    /** Motor rotations per hood rotation. */
    public static final double GEAR_RATIO = 60;

    public static final double PID_TOLERANCE_IN_HOOD_ROTATIONS = 0.002;
    public static final PIDFGains PID = new PIDFGains(20, 0, 0, 0, PID_TOLERANCE_IN_HOOD_ROTATIONS, 0);

    /** Output limit in both directions (volts). */
    public static final double MAX_OUTPUT_VOLTS = 0.75 * 12;

    /** Fully open, measured from the closed hard stop. Also the top soft limit. */
    public static final double MAX_OPEN_HOOD_ROTATIONS = 0.37;

    /** The hood is "at angle" within this distance of its target. */
    public static final double AT_ANGLE_TOLERANCE_HOOD_ROTATIONS = 0.005;

    // Homing (HomeHood): drive down slowly until the current stays high against the hard stop.
    public static final double HOMING_DUTY_CYCLE = 0.1;
    public static final double HOMING_CURRENT_THRESHOLD_AMPS = 25;
    public static final double HOMING_CURRENT_DEBOUNCE_SECONDS = 0.1;
    /** The current check is skipped this long after starting (the start-up current spike). */
    public static final double HOMING_IGNORE_START_SECONDS = 0.5;
    public static final double HOMING_TIMEOUT_SECONDS = 10;

    private HoodConstants() {}
}
