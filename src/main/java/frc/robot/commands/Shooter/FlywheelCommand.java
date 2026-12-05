package frc.robot.commands.Shooter;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.flywheel.FlywheelConstants;
import frc.robot.subsystems.Shooter.flywheel.FlywheelSubsystem;

/** Spins the flywheel to the shot-table RPM for the current distance to the hub. Never ends; stops when ended. */
public class FlywheelCommand extends Command {
    private final FlywheelSubsystem flywheel;
    private final DoubleSupplier distanceToHub;

    /**
     * Creates the command.
     *
     * @param flywheel      the flywheel
     * @param distanceToHub distance from the robot to the hub (meters), read every loop
     */
    public FlywheelCommand(FlywheelSubsystem flywheel, DoubleSupplier distanceToHub) {
        this.flywheel = flywheel;
        this.distanceToHub = distanceToHub;
        addRequirements(flywheel);
    }

    /** Sets the flywheel speed from the shot table for the current distance, and logs that distance. */
    @Override
    public void execute() {
        double distance = distanceToHub.getAsDouble();
        Logger.recordOutput("Shooter/Flywheel/DistanceToHub", distance);
        flywheel.setRPM(FlywheelConstants.getRPM(distance));
    }

    /**
     * Stops the flywheel.
     *
     * @param interrupted unused
     */
    @Override
    public void end(boolean interrupted) {
        flywheel.stop();
    }
}
