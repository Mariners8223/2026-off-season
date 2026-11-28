// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Shooter;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.flywheel.flyWheelConstants;
import frc.robot.subsystems.Shooter.flywheel.flyWheelsubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class flyWheelCommand extends Command {
  private final flyWheelsubsystem flywheel;
  private DoubleSupplier DistanceToHub;
  /** Creates a new flyWheelCommand. */
  public flyWheelCommand(flyWheelsubsystem flywheel, DoubleSupplier distanceToHub) {
    this.flywheel = flywheel;
    this.DistanceToHub=distanceToHub;
    addRequirements(flywheel);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}
  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    flywheel.setRPM(flyWheelConstants.getRPM(DistanceToHub.getAsDouble()));
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    flywheel.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
