// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Intake.Rollers;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.Timer;
import frc.robot.RobotContainer;
import edu.wpi.first.wpilibj2.command.Command;

/**
 * Runs the rollers forward at RollerConstants.DUTY_CYCLE.
 * If a roller stalls (see Rollers.isStalled()), it spins backwards at UNJAM_DUTY_CYCLE for
 * RobotContainer.ROLLER_UNJAM_SECONDS, then goes forward again. Stalls are ignored for STALL_IGNORE_AFTER_START_SECONDS
 * after every (re)start forward, because spinning up also draws high current.
 */
public class RollerCommands extends Command {
  private final Rollers roller;
  private final Timer forwardTimer = new Timer();
  private final Timer reverseTimer = new Timer();
  private boolean unjamming = false;

  /** Creates a new RollerCommands. */
  public RollerCommands(Rollers roller) {
    this.roller = roller;
    addRequirements(roller);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    goForward();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if (unjamming) {
      if (reverseTimer.hasElapsed(RobotContainer.ROLLER_UNJAM_SECONDS)) {
        goForward();
      }
    } else if (forwardTimer.hasElapsed(RollerConstants.STALL_IGNORE_AFTER_START_SECONDS) && roller.isStalled()) {
      unjamming = true;
      reverseTimer.restart();
      roller.setDutyCycle(RollerConstants.UNJAM_DUTY_CYCLE);
    }
    Logger.recordOutput("Intake/Rollers/Unjamming", unjamming);
  }

  private void goForward() {
    unjamming = false;
    forwardTimer.restart();
    roller.setDutyCycle(RollerConstants.DUTY_CYCLE);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    unjamming = false;
    Logger.recordOutput("Intake/Rollers/Unjamming", false);
    roller.stopMotor();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
