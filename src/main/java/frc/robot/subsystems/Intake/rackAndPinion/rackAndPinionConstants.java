package frc.robot.subsystems.Intake.rackAndPinion;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import frc.util.MarinersController.MarinersTalonFX;
import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.PIDFGains;

public class rackAndPinionConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.MOTOR;
    public static final int motorID = 16; 
    public static final PIDFGains PID = new PIDFGains(1, 0, 0);
    public static final int currentLimit = 100;
    public static final int currentThreshhold = 80;
    public static final double MAX_PINION_POWER = 0.1;
    public static final double pinionRotation = 6;
    public static final double STALL_CURRENT = 60;
    public static final double STALL_POSITION_CHANGE = 0.002; 
    public static final double STALL_TIME = 0.15;
    public static boolean isExtended = false;
    public static final double ShootTime = 5;
    public static final double rackAndPinionCloseAmoutWhenShooting = 0.5;
    public static final double CYCLE_TIME_SECONDS = 0.5; // time at each position while cycling
    public static final double CYCLE_HALF_SECONDS = 0.5; // time at half open while cycling
    public static final double CYCLE_FULL_SECONDS = 0.5; // time fully open while cycling
    public static final double GEAR_RATIO = 1;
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