// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Intake.rackAndPinion;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WaitCommand;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class Cycleintake extends Command {
  rackAndPinionSubsystem Rackandpinion = new rackAndPinionSubsystem();
  /** Creates a new Cycleintake. */
  public Cycleintake(rackAndPinionSubsystem rackandpinion) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.Rackandpinion = rackandpinion;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    Rackandpinion.extend();
    new WaitCommand(rackAndPinionConstants.CYCLE_HALF_SECONDS);
    Rackandpinion.extendTo(rackAndPinionConstants.pinionRotation - (rackAndPinionConstants.rackAndPinionCloseAmoutWhenShooting * rackAndPinionConstants.pinionRotation));
    new WaitCommand(rackAndPinionConstants.CYCLE_FULL_SECONDS);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    Rackandpinion.extend();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
