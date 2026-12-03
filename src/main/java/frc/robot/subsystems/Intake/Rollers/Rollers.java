// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Intake.Rollers;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.util.TunableNumber;

public class Rollers extends SubsystemBase {
  RollersIO io;
  private final RollersInputsAutoLogged inputs = new RollersInputsAutoLogged();
  private final Debouncer stallDebouncer = new Debouncer(RollerConstants.STALL_DEBOUNCE_SECONDS, DebounceType.kRising);
  private boolean stalled = false;
  private final TunableNumber tuningFirstDutyCycle = new TunableNumber("Rollers/First DutyCycle", 0);
  private final TunableNumber tuningSecondDutyCycle = new TunableNumber("Rollers/Second DutyCycle", 0);
  /** Creates a new Rollers. */
  public Rollers() {
    io = new RollersIOReal();
  }

  @Override
  public void periodic() {
    io.update(inputs);
    Logger.processInputs("Intake/Rollers", inputs);

    // Stalled = either roller pulls high current while barely turning, for STALL_DEBOUNCE_SECONDS.
    boolean firstStalled = inputs.firstCurrentAmps > RollerConstants.STALL_CURRENT_AMPS
        && Math.abs(inputs.firstVelocityRps) < RollerConstants.STALL_VELOCITY_RPS;
    boolean secondStalled = inputs.secondCurrentAmps > RollerConstants.STALL_CURRENT_AMPS
        && Math.abs(inputs.secondVelocityRps) < RollerConstants.STALL_VELOCITY_RPS;
    stalled = stallDebouncer.calculate(firstStalled || secondStalled);
    Logger.recordOutput("Intake/Rollers/Stalled", stalled);
  }

  /** True when a roller has been stuck (high current, almost no speed) for STALL_DEBOUNCE_SECONDS. */
  public boolean isStalled() {
    return stalled;
  }

  public void setDutyCycle(double dutyCycle)
  {
    io.setDutyCycle(dutyCycle);
  }
  public void stopMotor(){
    io.setDutyCycle(0);
  }

  /** Test mode: set each roller motor's duty cycle from AdvantageScope (/Tuning/Rollers/...). */
  public Command tuningCommand() {
    return startRun(
        () -> {
          tuningFirstDutyCycle.markSeen();
          tuningSecondDutyCycle.markSeen();
          stopMotor();
        },
        () -> {
          if (tuningFirstDutyCycle.hasChanged()) {
            io.setFirstDutyCycle(MathUtil.clamp(tuningFirstDutyCycle.get(), -1, 1));
          }
          if (tuningSecondDutyCycle.hasChanged()) {
            io.setSecondDutyCycle(MathUtil.clamp(tuningSecondDutyCycle.get(), -1, 1));
          }
        })
        .finallyDo(this::stopMotor)
        .withName("Rollers Tuning");
  }
}