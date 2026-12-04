package frc.robot.subsystems.Intake.transfer;

import edu.wpi.first.wpilibj2.command.Command;

/** Runs the transfer and funnel backwards (eject). Never ends; stops them when ended. */
public class TransferReverse extends Command {
    private final TransferSubsystem transfer;

    /**
     * Creates the command.
     *
     * @param transfer the transfer
     */
    public TransferReverse(TransferSubsystem transfer) {
        this.transfer = transfer;
        addRequirements(transfer);
    }

    /** Runs the transfer backwards at TransferConstants.DUTY_CYCLE. */
    @Override
    public void initialize() {
        transfer.setDutyCycle(TransferConstants.DUTY_CYCLE * -1);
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
