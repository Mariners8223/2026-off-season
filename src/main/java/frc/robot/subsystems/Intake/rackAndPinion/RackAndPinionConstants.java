package frc.robot.subsystems.Intake.rackAndPinion;

import edu.wpi.first.math.trajectory.TrapezoidProfile;
import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.PIDFGains;

/**
 * The rack-and-pinion that slides the intake in and out. Positions are motor rotations: 0 = in (where the robot
 * boots), negative = out.
 */
public final class RackAndPinionConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.MOTOR;
    public static final int MOTOR_ID = 16;
    public static final PIDFGains PID = new PIDFGains(7, 0, 0, 0.047);
    public static final int CURRENT_LIMIT = 50;
    public static final int CURRENT_THRESHOLD = 40;

    /** Full travel of the rack-and-pinion (rotations). This is the motor's soft limit, not how far it opens. */
    public static final double FULL_TRAVEL_ROTATIONS = -34;

    /**
     * HOW FAR THE INTAKE OPENS, as a fraction of full travel: 1.0 = all the way out (FULL_TRAVEL_ROTATIONS),
     * 0.8 = 80%. Change this to set it permanently. To try values live, edit "/Tuning/Intake/Open Fraction" in
     * AdvantageScope (Tuning Mode), then copy the value that works back here (the live value resets on reboot).
     */
    public static final double OPEN_FRACTION = 1.0;

    /**
     * HOW FAR THE INTAKE GOES IN WHILE SHOOTING, as a fraction of how far it's open: 0.3 = it moves back and forth
     * between fully open and 30% of the way in. Change this to set it permanently. To try values live, edit
     * "/Tuning/Intake/Shooting Cycle Fraction" in AdvantageScope (Tuning Mode), then copy the value back here.
     */
    public static final double SHOOTING_CYCLE_FRACTION = 0.4;

    /** While cycling during shooting: the wait after moving fully open. */
    public static final double CYCLE_OPEN_HOLD_SECONDS = 0.5;

    /** While cycling during shooting: the wait after pulling in. */
    public static final double CYCLE_PULLED_IN_HOLD_SECONDS = 0.5;

    /**
     * While intaking (SlightlyOpenAndCloseIntake): the intake rocks between fully open and this fraction of open
     * (0.75 = 75% of the way out).
     */
    public static final double INTAKE_WIGGLE_FRACTION = 0.75;

    /** While intaking: the time each of the two wiggle moves gets before the next one is sent. */
    public static final double INTAKE_WIGGLE_HOLD_SECONDS = 0.5;

    /**
     * HOW FAR THE INTAKE GOES IN WHILE AGITATING (intake out, not intaking; see RobotContainer.agitateIntake), as a
     * fraction of open: 0.85 = it rocks between fully open and 85% of the way out. Smaller = bigger moves. To try
     * values live, edit "/Tuning/Intake/Agitate Fraction" in AdvantageScope (Tuning Mode), then copy the value back.
     */
    public static final double AGITATE_FRACTION = 0.85;

    /** While agitating: the time each of the two moves gets before the next one is sent. */
    public static final double AGITATE_HOLD_SECONDS = 0.4;

    /**
     * Extending with the intake button ends once the intake is open, or after this long (a full open takes about
     * 1.3 s), so agitating can take over.
     */
    public static final double EXTEND_MAX_SECONDS = 2.0;

    /**
     * Extra volts pushing inward (toward 0) while the intake is sent in (retract), so it doesn't slowly slide out.
     * Added on top of the position PID, so at rest it leans on the end instead of sagging off it. Keep it small:
     * about 0.4 V stalled is ~12 A, well under STALL_CURRENT_AMPS.
     */
    public static final double HOLD_IN_VOLTS = 0.4;

    /** Extra volts pushing outward while the intake is sent fully open (extend). Same idea as HOLD_IN_VOLTS. */
    public static final double HOLD_OUT_VOLTS = 0.4;

    /**
     * Within this many rotations of 0 the intake counts as closed (used by the intake button's toggle), and within
     * this many of the open position it counts as open.
     */
    public static final double CLOSED_TOLERANCE_ROTATIONS = 1.0;

    // Stall: the current stays above STALL_CURRENT_AMPS for STALL_DEBOUNCE_SECONDS. The motor is then stopped.
    public static final double STALL_CURRENT_AMPS = 30;
    /** Moving less than this per loop counts as "not moving" (logged as enchoderStalled). */
    public static final double STALL_POSITION_CHANGE_ROTATIONS = 0.002;
    public static final double STALL_DEBOUNCE_SECONDS = 0.15;
    /** Seconds after each new move during which a current spike doesn't count as a stall. */
    public static final double STALL_GRACE_SECONDS = 0.3;

    // Motion profile: the max velocity is what MAX_DUTY_CYCLE gives at free speed.
    public static final double GEAR_RATIO = 1;
    public static final double MAX_DUTY_CYCLE = 0.34;
    public static final double MOTOR_FREE_SPEED_RPS = 6000.0 / 60.0;
    public static final double MAX_VELOCITY = MAX_DUTY_CYCLE * MOTOR_FREE_SPEED_RPS / GEAR_RATIO;
    public static final double MAX_ACCELERATION = MAX_VELOCITY * 3;
    public static final TrapezoidProfile.Constraints PROFILE_CONSTRAINTS =
            new TrapezoidProfile.Constraints(MAX_VELOCITY, MAX_ACCELERATION);

    /** Where the intake was last sent (shown on the dashboard as "intakeState"). */
    public enum RackAndPinionState {
        OPEN,
        HALF,
        CLOSE
    }

    private RackAndPinionConstants() {}
}
