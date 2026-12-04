package frc.robot.subsystems.Intake.rackAndPinion;

import edu.wpi.first.wpilibj2.command.Command;

/**
 * Meant to move the intake to 75% open and back to open. Both moves are sent in the same loop, so in practice it only
 * goes to the open position (state HALF). Never ends.
 */
public class SlightlyOpenAndCloseIntake extends Command {
    private final RackAndPinionSubsystem rackAndPinion;

    /**
     * Creates the command.
     *
     * @param rackAndPinion the intake rack-and-pinion
     */
    public SlightlyOpenAndCloseIntake(RackAndPinionSubsystem rackAndPinion) {
        this.rackAndPinion = rackAndPinion;
        addRequirements(rackAndPinion);
    }

    /** Sends the intake to 75% open and then right away to the open position (see the class comment). */
    @Override
    public void initialize() {
        rackAndPinion.extendTo(rackAndPinion.getOpenPosition() * 0.75);
        rackAndPinion.extendTo(rackAndPinion.getOpenPosition());
    }
}
