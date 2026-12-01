// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Shooter;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter.hood.hoodSubsystem;

public class openHood extends Command {
  private final hoodSubsystem hood;
  // Store the supplier itself, not the double
  private final DoubleSupplier percentSupplier;

  /** Opens the hood to the percent from the supplier (0 = closed, 1 = fully open), read again every loop. */
  public openHood(hoodSubsystem hood, DoubleSupplier percent) {
    this.hood = hood;
    this.percentSupplier = percent;
    addRequirements(hood);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
      // Get the latest double value from the supplier every 20ms loop
      hood.openToPercent(percentSupplier.getAsDouble());
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    hood.close();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}