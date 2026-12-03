package frc.robot.subsystems.Intake.Rollers;

import frc.util.MarinersController.MarinersController.ControllerLocation;

/** Add your docs here. */
public class RollerConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.MOTOR;
    public static final int MOTOR_ID = 14; 
    public static final int SEC_MOTOR_ID = 15; 
    public static final boolean IS_INVERTED = true;
    public static final boolean IS_SEC_INVERTED = false; 
    public static final double GEAR_RATIO = 3;
    public static final double DUTY_CYCLE = 0.6; // intake, feed and start-rollers; eject runs at -DUTY_CYCLE

    public static final int CURRENT_LIMIT = 80;
    public static final int CURRENT_THRESHOLD = 100;
    public static final double maxVelocity = 5;
    public static final double acceleration = 2;

}
