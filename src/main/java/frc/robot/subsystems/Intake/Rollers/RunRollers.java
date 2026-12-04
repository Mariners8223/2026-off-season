package frc.robot.subsystems.Intake.Rollers;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotContainer;

/**
 * Runs the rollers forward at {@link RollerConstants#DUTY_CYCLE}. If a roller stalls ({@link Rollers#isStalled()}),
 * it spins backwards at {@link RollerConstants#UNJAM_DUTY_CYCLE} for {@link RobotContainer#ROLLER_UNJAM_SECONDS},
 * then goes forward again. Stalls are ignored for {@link RollerConstants#STALL_IGNORE_AFTER_START_SECONDS} after
 * every (re)start forward, because spinning up also draws high current. Never ends; stops the rollers when ended.
 */
public class RunRollers extends Command {
    private final Rollers rollers;
    private final Timer forwardTimer = new Timer();
    private final Timer reverseTimer = new Timer();
    private boolean unjamming = false;

    /**
     * Creates the command.
     *
     * @param rollers the intake rollers
     */
    public RunRollers(Rollers rollers) {
        this.rollers = rollers;
        addRequirements(rollers);
    }

    /** Starts the rollers forward. */
    @Override
    public void initialize() {
        goForward();
    }

    /**
     * On a stall, runs the rollers backwards for RobotContainer.ROLLER_UNJAM_SECONDS, then forward again.
     * Stalls in the first RollerConstants.STALL_IGNORE_AFTER_START_SECONDS after going forward are ignored.
     */
    @Override
    public void execute() {
        if (unjamming) {
            if (reverseTimer.hasElapsed(RobotContainer.ROLLER_UNJAM_SECONDS)) {
                goForward();
            }
        } else if (forwardTimer.hasElapsed(RollerConstants.STALL_IGNORE_AFTER_START_SECONDS) && rollers.isStalled()) {
            unjamming = true;
            reverseTimer.restart();
            rollers.setDutyCycle(RollerConstants.UNJAM_DUTY_CYCLE);
        }
        Logger.recordOutput("Intake/Rollers/Unjamming", unjamming);
    }

    /** Starts (or restarts) spinning forward and restarts the stall-ignore timer. */
    private void goForward() {
        unjamming = false;
        forwardTimer.restart();
        rollers.setDutyCycle(RollerConstants.DUTY_CYCLE);
    }

    /**
     * Stops the rollers.
     *
     * @param interrupted unused
     */
    @Override
    public void end(boolean interrupted) {
        unjamming = false;
        Logger.recordOutput("Intake/Rollers/Unjamming", false);
        rollers.stopMotor();
    }
}
