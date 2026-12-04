package frc.robot.subsystems.Intake.rackAndPinion;

import edu.wpi.first.wpilibj2.command.Command;

/** Clears any stall and pulls the intake in. Never ends (holds the subsystem until interrupted). */
public class IntakeFullRetraction extends Command {
    private final RackAndPinionSubsystem rackAndPinion;

    /**
     * Creates the command.
     *
     * @param rackAndPinion the intake rack-and-pinion
     */
    public IntakeFullRetraction(RackAndPinionSubsystem rackAndPinion) {
        this.rackAndPinion = rackAndPinion;
        addRequirements(rackAndPinion);
    }

    /** Clears the stall lock and pulls the intake fully in. */
    @Override
    public void initialize() {
        rackAndPinion.clearStall();
        rackAndPinion.retract();
    }
}
