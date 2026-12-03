// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.Intake.Rollers;

import frc.util.MarinersController.MarinersTalonFX;

import static edu.wpi.first.units.Units.Second;

import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;

public class RollersIOReal implements RollersIO {
    private final MarinersTalonFX FirstMotor;
    private final MarinersTalonFX SecondMotor;

    public RollersIOReal(){
        FirstMotor = new MarinersTalonFX("Intake/First Rollers Motor", RollerConstants.CONTROLLER_LOCATION,
                                    RollerConstants.MOTOR_ID);

        FirstMotor.setCurrentLimits(RollerConstants.CURRENT_LIMIT, RollerConstants.CURRENT_THRESHOLD);
        FirstMotor.setMotorInverted(RollerConstants.IS_INVERTED);
        FirstMotor.setProfile(new Constraints(RollerConstants.maxVelocity, RollerConstants.acceleration));
        FirstMotor.getMeasurements().setGearRatio(RollerConstants.GEAR_RATIO);
        FirstMotor.setMotorIdleMode(false);

        SecondMotor = new MarinersTalonFX("Intake/Secend Rollers Motor", RollerConstants.CONTROLLER_LOCATION,
                                    RollerConstants.SEC_MOTOR_ID);

        SecondMotor.setCurrentLimits(RollerConstants.CURRENT_LIMIT, RollerConstants.CURRENT_THRESHOLD);
        SecondMotor.setMotorInverted(RollerConstants.IS_SEC_INVERTED);
        SecondMotor.setProfile(new Constraints(RollerConstants.maxVelocity, RollerConstants.acceleration));
        SecondMotor.getMeasurements().setGearRatio(RollerConstants.GEAR_RATIO);
        SecondMotor.setMotorIdleMode(false);

        // Faster current updates (default is 10 Hz) so stalls are seen quickly.
        FirstMotor.getMotor().getStatorCurrent().setUpdateFrequency(50);
        SecondMotor.getMotor().getStatorCurrent().setUpdateFrequency(50);
    }

        @Override
        public void update(RollersInputs inputs) {
            inputs.firstCurrentAmps = Math.abs(FirstMotor.getMotor().getStatorCurrent().getValueAsDouble());
            inputs.secondCurrentAmps = Math.abs(SecondMotor.getMotor().getStatorCurrent().getValueAsDouble());
            inputs.firstVelocityRps = FirstMotor.getVelocity();
            inputs.secondVelocityRps = SecondMotor.getVelocity();
        }


        public void setDutyCycle(double dutyCycle){
            FirstMotor.setDutyCycle(dutyCycle);
            SecondMotor.setDutyCycle(dutyCycle);
        }

        public void setFirstDutyCycle(double dutyCycle){
            FirstMotor.setDutyCycle(dutyCycle);
        }

        public void setSecondDutyCycle(double dutyCycle){
            SecondMotor.setDutyCycle(dutyCycle);
        }
    }
