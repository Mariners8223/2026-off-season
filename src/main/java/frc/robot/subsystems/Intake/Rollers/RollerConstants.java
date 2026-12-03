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

    // Stall / unjam (used by RollerCommands). Starting guesses: tune them from the
    // "Intake/Rollers" currents and velocities in AdvantageScope.
    /** A roller counts as stalled when its stator current is above this... */
    public static final double STALL_CURRENT_AMPS = 40;
    /** ...while it turns slower than this (roller rotations per second, after GEAR_RATIO)... */
    public static final double STALL_VELOCITY_RPS = 1;
    /** ...for at least this long. */
    public static final double STALL_DEBOUNCE_SECONDS = 0.2;
    /** Ignore stalls for this long after the rollers (re)start forward, since spin-up also draws high current. */
    public static final double STALL_IGNORE_AFTER_START_SECONDS = 0.3;
    /** How long to spin backwards after a stall. */
    public static final double UNJAM_REVERSE_SECONDS = 0.5;
    /** Duty cycle while unjamming (backwards). */
    public static final double UNJAM_DUTY_CYCLE = -DUTY_CYCLE;

}
