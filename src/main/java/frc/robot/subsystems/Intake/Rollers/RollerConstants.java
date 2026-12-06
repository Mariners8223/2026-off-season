package frc.robot.subsystems.Intake.Rollers;

import frc.util.MarinersController.MarinersController.ControllerLocation;

/** Intake rollers: two TalonFX motors run together at the same duty cycle. */
public final class RollerConstants {
    public static final ControllerLocation CONTROLLER_LOCATION = ControllerLocation.MOTOR;
    public static final int FIRST_MOTOR_ID = 14;
    public static final int SECOND_MOTOR_ID = 15;
    public static final boolean IS_FIRST_INVERTED = true;
    public static final boolean IS_SECOND_INVERTED = false;
    public static final double GEAR_RATIO = 3;

    /** Intake, feed and "start rollers" run at this; eject runs at -DUTY_CYCLE. */
    public static final double DUTY_CYCLE = 0.8;

    public static final int CURRENT_LIMIT = 80;
    public static final int CURRENT_THRESHOLD = 100;

    /** Motion profile set on both motors (not used: the rollers only run open loop). */
    public static final double MAX_VELOCITY = 5;
    public static final double MAX_ACCELERATION = 2;

    // Stall / unjam (used by RunRollers). Starting guesses: tune them from the "Intake/Rollers" currents and
    // velocities in AdvantageScope.
    /** A roller counts as stalled when its stator current is above this... */
    public static final double STALL_CURRENT_AMPS = 40;
    /** ...while it turns slower than this (roller rotations per second, after GEAR_RATIO)... */
    public static final double STALL_VELOCITY_RPS = 1;
    /** ...for at least this long. */
    public static final double STALL_DEBOUNCE_SECONDS = 0.2;
    /** Ignore stalls for this long after the rollers (re)start forward, since spin-up also draws high current. */
    public static final double STALL_IGNORE_AFTER_START_SECONDS = 0.3;
    /** Duty cycle while unjamming (backwards). How long it unjams: RobotContainer.ROLLER_UNJAM_SECONDS. */
    public static final double UNJAM_DUTY_CYCLE = -DUTY_CYCLE;

    private RollerConstants() {}
}
