package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.hood.HoodConstants;
import frc.robot.subsystems.Shooter.hood.HoodSubsystem;

/**
 * Finds the hood's closed position: drives the hood down slowly with the soft limits off until the current stays
 * high (the hard stop), then zeroes the encoder and marks the hood as homed. Gives up after
 * {@link HoodConstants#HOMING_TIMEOUT_SECONDS} without zeroing. Soft limits are turned back on at the end.
 */
public class HomeHood extends Command {
    private final HoodSubsystem hood;

    /** Time since homing started. */
    private final Timer homingTimer = new Timer();

    /** Time the current has been above the threshold without a break. */
    private final Timer statorCurrentTimer = new Timer();

    /**
     * Creates the command.
     *
     * @param hood the hood to home
     */
    public HomeHood(HoodSubsystem hood) {
        this.hood = hood;
        addRequirements(hood);
    }

    /** Marks the hood as not homed, turns off its soft limits and starts the timers. */
    @Override
    public void initialize() {
        hood.setHomed(false);
        hood.setSoftLimitsEnabled(false);
        statorCurrentTimer.stop();
        statorCurrentTimer.reset();
        homingTimer.restart();
    }

    /**
     * Drives the hood closed and times how long the stator current has been high (ignoring the first
     * HOMING_IGNORE_START_SECONDS).
     */
    @Override
    public void execute() {
        hood.setDutyCycle(-HoodConstants.HOMING_DUTY_CYCLE);
        boolean currentHigh = homingTimer.hasElapsed(HoodConstants.HOMING_IGNORE_START_SECONDS)
                && Math.abs(hood.getStatorCurrent()) > HoodConstants.HOMING_CURRENT_THRESHOLD_AMPS;

        if (currentHigh) {
            statorCurrentTimer.start();
        } else {
            statorCurrentTimer.stop();
            statorCurrentTimer.reset();
        }
    }

    /**
     * Stops the hood. If it reached the hard stop, zeroes the encoder and marks it homed; otherwise only warns.
     * Turns the soft limits back on.
     *
     * @param interrupted true if the command was cancelled (the encoder is then not reset)
     */
    @Override
    public void end(boolean interrupted) {
        hood.setDutyCycle(0);
        if (!interrupted && hitHardStop()) {
            hood.resetAngleEncoder();
            hood.setHomed(true);
        } else {
            DriverStation.reportWarning("Hood: homing did not finish (timeout or interrupted), encoder not reset",
                    false);
        }
        hood.setSoftLimitsEnabled(true);
    }

    /**
     * Checks whether homing is done.
     *
     * @return true at the hard stop or after HOMING_TIMEOUT_SECONDS
     */
    @Override
    public boolean isFinished() {
        return hitHardStop() || homingTimer.hasElapsed(HoodConstants.HOMING_TIMEOUT_SECONDS);
    }

    /**
     * Checks whether the hood is pushing against the hard stop.
     *
     * @return true once the current has stayed high for {@link HoodConstants#HOMING_CURRENT_DEBOUNCE_SECONDS}
     */
    private boolean hitHardStop() {
        return statorCurrentTimer.hasElapsed(HoodConstants.HOMING_CURRENT_DEBOUNCE_SECONDS);
    }
}
