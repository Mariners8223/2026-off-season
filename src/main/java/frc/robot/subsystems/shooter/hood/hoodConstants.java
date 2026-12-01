package frc.robot.subsystems.Shooter.hood;

import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.PIDFGains;

public class hoodConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.RIO;
    public static final double PID_TOLERANCE_IN_HOOD_ROTATIONS = 0.002;

    public static final PIDFGains PID = new PIDFGains(20, 0, 0, 0, PID_TOLERANCE_IN_HOOD_ROTATIONS, 0);
    public static final int MOTOR_ID = 18; // TODO: real CAN ID 
    public static final int CURRENT_LIMIT = 100;
    public static final int CURRENT_THRESHOLD = 80;
    public static final boolean IS_INVERTED = false;
    public static final double HOOD_SPEED = 0.75 * 12;
    public static final double TUNING_MAX_DUTY_CYCLE = HOOD_SPEED / 12;
    public static final double GEAR_RATIO = 60;

    // Despite the names, these are HOOD rotations (after GEAR_RATIO), since getPosition() already divides by GEAR_RATIO.
    public static final double MAX_ANGLE_MOVEMENT_IN_MOTOR_ROTATIONS = 0.39;
    public static final double POSITION_TOLERANCE_IN_MOTOR_ROTATIONS = 0.01;

    public static final double HOMING_DUTY_CYCLE = 0.1; 
    public static final double HOMING_CURRENT_THRESHOLD_AMPS = 30; 
    public static final double HOMING_CURRENT_DEBOUNCE_SECONDS = 0.1; 
    public static final double HOMING_IGNORE_START_SECONDS = 0.5;
    public static final double HOMING_TIMEOUT_SECONDS = 10;

    public static final double SYSID_RAMP_VOLTS_PER_SECOND = 0.5;
    public static final double SYSID_STEP_VOLTS = 2;
    public static final double SYSID_TIMEOUT_SECONDS = 4;
    public static final double SYSID_LIMIT_MARGIN_IN_MOTOR_ROTATIONS = 0.5;


    //LERP constants(linear interpolation)
    public static final double LERP_MIN_VAL = 0;
    public static final double LERP_MAX_VALUE = 100;

}