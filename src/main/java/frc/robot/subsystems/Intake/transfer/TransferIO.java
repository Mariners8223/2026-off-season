package frc.robot.subsystems.Intake.transfer;

/** Hardware layer of the transfer and funnel. Nothing is logged here (the motors log themselves). */
public interface TransferIO {
    /**
     * Runs the transfer and the funnel open loop.
     *
     * @param dutyCycle the output, -1 to 1 (positive = toward the shooter)
     */
    void setDutyCycle(double dutyCycle);
}
