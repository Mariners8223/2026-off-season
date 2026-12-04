package frc.robot.subsystems.Intake.Rollers;

import edu.wpi.first.wpilibj2.command.Command;

/** Runs the rollers backwards (eject) at -{@link RollerConstants#DUTY_CYCLE}. Never ends; stops when ended. */
public class RollersReverse extends Command {
    private final Rollers rollers;

    /**
     * Creates the command.
     *
     * @param rollers the intake rollers
     */
    public RollersReverse(Rollers rollers) {
        this.rollers = rollers;
        addRequirements(rollers);
    }

    /** Runs the rollers backwards at RollerConstants.DUTY_CYCLE. */
    @Override
    public void initialize() {
        rollers.setDutyCycle(RollerConstants.DUTY_CYCLE * -1);
    }

    /**
     * Stops the rollers.
     *
     * @param interrupted unused
     */
    @Override
    public void end(boolean interrupted) {
        rollers.setDutyCycle(0);
    }
}
