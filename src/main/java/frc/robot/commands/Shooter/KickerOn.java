package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.kicker.KickerConstants;
import frc.robot.subsystems.Shooter.kicker.KickerSubsystem;

/** Runs the kicker at {@link KickerConstants#DUTY_CYCLE} to feed the flywheel. Never ends; stops when ended. */
public class KickerOn extends Command {
    private final KickerSubsystem kicker;

    /**
     * Creates the command.
     *
     * @param kicker the kicker
     */
    public KickerOn(KickerSubsystem kicker) {
        this.kicker = kicker;
        addRequirements(kicker);
    }

    /** Runs the kicker at KickerConstants.DUTY_CYCLE. */
    @Override
    public void execute() {
        kicker.setDutyCycle(KickerConstants.DUTY_CYCLE);
    }

    /**
     * Stops the kicker.
     *
     * @param interrupted unused
     */
    @Override
    public void end(boolean interrupted) {
        kicker.stop();
    }
}
