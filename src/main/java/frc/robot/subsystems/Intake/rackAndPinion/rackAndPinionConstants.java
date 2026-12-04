package frc.robot.subsystems.Intake.rackAndPinion;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import frc.util.MarinersController.MarinersTalonFX;
import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.PIDFGains;

public class rackAndPinionConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.MOTOR;
    public static final int motorID = 16; 
    public static final PIDFGains PID = new PIDFGains(7, 0, 0,0.047);
    public static final int currentLimit = 50;
    public static final int currentThreshhold = 40;
    public static final double MAX_PINION_DUTYCYCLE = 0.34;
    /** Full travel of the rack-and-pinion (rotations). This is the motor's soft limit, not how far it opens. */
    public static final double pinionRotation = -34;
    /**
     * HOW FAR THE INTAKE OPENS, as a fraction of full travel: 1.0 = all the way out (pinionRotation), 0.8 = 80%.
     * Change this to set it permanently. To try values live, edit "/Tuning/Intake/Open Fraction" in AdvantageScope
     * (Tuning Mode), then copy the value that works back here (the live value resets when the robot reboots).
     */
    public static final double OPEN_FRACTION = 1.0;
    public static final double STALL_CURRENT = 30;
    public static final double STALL_POSITION_CHANGE = 0.002; 
    public static final double STALL_TIME = 0.15;
    /** Seconds after each new move during which a current spike doesn't count as a stall. */
    public static final double STALL_GRACE_SECONDS = 0.3;
    /** Within this many rotations of 0 the intake counts as closed (used by the square toggle). */
    public static final double CLOSED_TOLERANCE_ROTATIONS = 1.0;
    public static boolean isExtended = false;
    public static final double ShootTime = 5;
    /**
     * HOW FAR THE INTAKE GOES IN WHILE SHOOTING (R1 and cross), as a fraction of how far it's open:
     * 0.3 = it moves back and forth between fully open and 30% of the way in.
     * Change this to set it permanently. To try values live, edit "/Tuning/Intake/Shooting Cycle Fraction"
     * in AdvantageScope (Tuning Mode), then copy the value that works back here.
     */
    public static final double rackAndPinionCloseAmoutWhenShooting = 0.3;
    public static final double CYCLE_TIME_SECONDS = 0.5;
    public static final double CYCLE_HALF_SECONDS = 0.5; 
    public static final double CYCLE_FULL_SECONDS = 0.5; 
    public static final double GEAR_RATIO = 1;
    public static final double MOTOR_FREE_SPEED_RPS = 6000.0 / 60.0;   
    public static final double MAX_VELOCITY =                          
        MAX_PINION_DUTYCYCLE * MOTOR_FREE_SPEED_RPS / GEAR_RATIO;
    public static final double MAX_ACCEL = MAX_VELOCITY * 3;           
    public static final TrapezoidProfile.Constraints PROFILE_CONSTRAINTS =
        new TrapezoidProfile.Constraints(MAX_VELOCITY, MAX_ACCEL);

    private static final Debouncer stallCurrentDebouncer = new Debouncer(STALL_TIME, DebounceType.kRising);
    private static final Debouncer stallEnchoderDebouncer = new Debouncer(STALL_TIME, DebounceType.kRising);

    private static double lastEnchoderPosition = 0;

    public static enum rackAndPinionState {
        OPEN, 
        HALF,
        CLOSE
    }
    public static rackAndPinionState currentPinionState = rackAndPinionState.CLOSE;
    public static double getCurrent(MarinersTalonFX motor) {
        return Math.abs(motor.getMotor().getStatorCurrent().getValueAsDouble());
    }

    public static double getEnchoder(MarinersTalonFX motor) {
        return motor.getPosition();
    }

    public static boolean highCurrent(double current) {
        return current > STALL_CURRENT;
    }

    public static boolean isCurrentStalled(double current) {
        return stallCurrentDebouncer.calculate(highCurrent(current));
    }

    public static boolean isEnchoderStalled(double enchoderPosition) {
        double change = Math.abs(enchoderPosition - lastEnchoderPosition);
        lastEnchoderPosition = enchoderPosition;
        return stallEnchoderDebouncer.calculate(change < STALL_POSITION_CHANGE);
    }
}