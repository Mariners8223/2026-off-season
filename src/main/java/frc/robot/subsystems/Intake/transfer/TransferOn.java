package frc.robot.subsystems.Intake.transfer;

import edu.wpi.first.wpilibj2.command.Command;

/** Runs the transfer and funnel toward the shooter. Never ends; stops them when ended. */
public class TransferOn extends Command {
    private final TransferSubsystem transfer;

    /**
     * Creates the command.
     *
     * @param transfer the transfer
     */
    public TransferOn(TransferSubsystem transfer) {
        this.transfer = transfer;
        addRequirements(transfer);
    }

    /** Runs the transfer at TransferConstants.DUTY_CYCLE. */
    @Override
    public void initialize() {
        transfer.setDutyCycle(TransferConstants.DUTY_CYCLE);
    }

    /**
     * Stops the transfer.
     *
     * @param interrupted unused
     */
    @Override
    public void end(boolean interrupted) {
        transfer.stop();
    }
}
