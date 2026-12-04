package frc.robot.subsystems.Intake.rackAndPinion;

import edu.wpi.first.wpilibj2.command.Command;

/** Clears any stall and opens the intake. Never ends (holds the subsystem until interrupted). */
public class IntakeFullExtension extends Command {
    private final RackAndPinionSubsystem rackAndPinion;

    /**
     * Creates the command.
     *
     * @param rackAndPinion the intake rack-and-pinion
     */
    public IntakeFullExtension(RackAndPinionSubsystem rackAndPinion) {
        this.rackAndPinion = rackAndPinion;
        addRequirements(rackAndPinion);
    }

    /** Clears the stall lock and sends the intake fully out. */
    @Override
    public void initialize() {
        rackAndPinion.clearStall();
        rackAndPinion.extend();
    }
}
