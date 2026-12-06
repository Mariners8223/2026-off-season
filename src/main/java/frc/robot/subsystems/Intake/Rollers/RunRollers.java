package frc.robot.subsystems.Intake.Rollers;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotContainer;

/**
 * Runs the rollers forward at {@link RollerConstants#DUTY_CYCLE}. If a roller stalls ({@link Rollers#isStalled()}),
 * it spins backwards at {@link RollerConstants#UNJAM_DUTY_CYCLE} for {@link RobotContainer#ROLLER_UNJAM_SECONDS},
 * then goes forward again. Stalls are ignored for {@link RollerConstants#STALL_IGNORE_AFTER_START_SECONDS} after
 * every (re)start forward, because spinning up also draws high current. The output is sent every loop, so a command
 * that drives the rollers without claiming them (like the intake retract) can't leave them stopped. Never ends; stops
 * the rollers when ended.
 * <p>
 * {@link #whenFree} makes one that doesn't claim the rollers, for a feed that must not cancel the intake.
 */
public class RunRollers extends Command {
    private final Rollers rollers;

    /** false for {@link #whenFree}: the rollers aren't a requirement, and are only driven while no command owns them. */
    private final boolean claimsRollers;

    private final Timer forwardTimer = new Timer();
    private final Timer reverseTimer = new Timer();
    private boolean unjamming = false;

    /** Whether this command is driving the rollers now (always, while it claims them). */
    private boolean driving = false;

    /**
     * Creates the command. It claims the rollers, so it cancels any other command using them.
     *
     * @param rollers the intake rollers
     */
    public RunRollers(Rollers rollers) {
        this(rollers, true);
    }

    /**
     * Creates the command.
     *
     * @param rollers       the intake rollers
     * @param claimsRollers true to require the rollers; false to drive them only while no other command owns them
     */
    private RunRollers(Rollers rollers, boolean claimsRollers) {
        this.rollers = rollers;
        this.claimsRollers = claimsRollers;
        if (claimsRollers) {
            addRequirements(rollers);
        }
    }

    /**
     * Creates a RunRollers that doesn't claim the rollers, so it never cancels a command that uses them (such as the
     * L1 intake) and isn't cancelled by one. While another command owns the rollers it leaves them alone; when that
     * command ends, it starts them forward again.
     *
     * @param rollers the intake rollers
     * @return the command
     */
    public static RunRollers whenFree(Rollers rollers) {
        return new RunRollers(rollers, false);
    }

    /**
     * Checks whether this command may drive the rollers now.
     *
     * @return true if it claims them, or if no command owns them
     */
    private boolean canDrive() {
        return claimsRollers || rollers.getCurrentCommand() == null;
    }

    /** Starts the rollers forward (for {@link #whenFree}, only if no command owns them). */
    @Override
    public void initialize() {
        driving = false;
        unjamming = false;
        if (canDrive()) {
            goForward();
        }
    }

    /**
     * Keeps the rollers forward. On a stall, runs them backwards for RobotContainer.ROLLER_UNJAM_SECONDS, then
     * forward again. Stalls in the first RollerConstants.STALL_IGNORE_AFTER_START_SECONDS after going forward are
     * ignored. A {@link #whenFree} command lets go while another command owns the rollers and starts over after.
     */
    @Override
    public void execute() {
        if (!canDrive()) {
            driving = false;
            unjamming = false;
            return;
        }
        if (!driving) {
            goForward();
        } else if (unjamming) {
            if (reverseTimer.hasElapsed(RobotContainer.ROLLER_UNJAM_SECONDS)) {
                goForward();
            } else {
                rollers.setDutyCycle(RollerConstants.UNJAM_DUTY_CYCLE);
            }
        } else if (forwardTimer.hasElapsed(RollerConstants.STALL_IGNORE_AFTER_START_SECONDS) && rollers.isStalled()) {
            unjamming = true;
            reverseTimer.restart();
            rollers.setDutyCycle(RollerConstants.UNJAM_DUTY_CYCLE);
        } else {
            rollers.setDutyCycle(RollerConstants.DUTY_CYCLE);
        }
        // Only the command driving the rollers logs, so two RunRollers never write this key in the same loop.
        Logger.recordOutput("Intake/Rollers/Unjamming", unjamming);
    }

    /** Starts (or restarts) spinning forward and restarts the stall-ignore timer. */
    private void goForward() {
        driving = true;
        unjamming = false;
        forwardTimer.restart();
        rollers.setDutyCycle(RollerConstants.DUTY_CYCLE);
    }

    /**
     * Stops the rollers if this command was driving them and, for {@link #whenFree}, no other command owns them now.
     *
     * @param interrupted unused
     */
    @Override
    public void end(boolean interrupted) {
        if (driving) {
            Logger.recordOutput("Intake/Rollers/Unjamming", false);
            if (canDrive()) {
                rollers.stopMotor();
            }
        }
        driving = false;
        unjamming = false;
    }
}
