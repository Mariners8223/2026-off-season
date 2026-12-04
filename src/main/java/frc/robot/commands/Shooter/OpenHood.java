package frc.robot.commands.Shooter;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.hood.HoodSubsystem;

/** Keeps the hood at the shot-table angle for the current distance to the hub. Never ends; closes when ended. */
public class OpenHood extends Command {
    private final HoodSubsystem hood;
    private final DoubleSupplier distanceToHub;

    /**
     * Creates the command.
     *
     * @param hood          the hood
     * @param distanceToHub distance from the robot to the hub (meters), read every loop
     */
    public OpenHood(HoodSubsystem hood, DoubleSupplier distanceToHub) {
        this.hood = hood;
        this.distanceToHub = distanceToHub;
        addRequirements(hood);
    }

    /** Opens the hood for the current distance. */
    @Override
    public void execute() {
        hood.open(distanceToHub.getAsDouble(), false);
    }

    /**
     * Closes the hood.
     *
     * @param interrupted unused
     */
    @Override
    public void end(boolean interrupted) {
        hood.open(0, true);
    }
}
