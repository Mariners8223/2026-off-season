package frc.robot.subsystems.Intake.Rollers;

import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import frc.util.MarinersController.MarinersTalonFX;

/** The two roller TalonFX motors. Both coast when stopped. */
public class RollersIOReal implements RollersIO {
    private final MarinersTalonFX firstMotor;
    // private final MarinersTalonFX secondMotor;

    /** Creates and configures both motors. */
    public RollersIOReal() {
        firstMotor = new MarinersTalonFX("Intake/First Rollers Motor", RollerConstants.CONTROLLER_LOCATION,
                RollerConstants.FIRST_MOTOR_ID);

        firstMotor.setCurrentLimits(RollerConstants.CURRENT_LIMIT, RollerConstants.CURRENT_THRESHOLD);
        firstMotor.setMotorInverted(RollerConstants.IS_FIRST_INVERTED);
        firstMotor.setProfile(new Constraints(RollerConstants.MAX_VELOCITY, RollerConstants.MAX_ACCELERATION));
        firstMotor.getMeasurements().setGearRatio(RollerConstants.GEAR_RATIO);
        firstMotor.setMotorIdleMode(false);

        // secondMotor = new MarinersTalonFX("Intake/Secend Rollers Motor", RollerConstants.CONTROLLER_LOCATION,
        //         RollerConstants.SECOND_MOTOR_ID);

        // secondMotor.setCurrentLimits(RollerConstants.CURRENT_LIMIT, RollerConstants.CURRENT_THRESHOLD);
        // secondMotor.setMotorInverted(RollerConstants.IS_SECOND_INVERTED);
        // secondMotor.setProfile(new Constraints(RollerConstants.MAX_VELOCITY, RollerConstants.MAX_ACCELERATION));
        // secondMotor.getMeasurements().setGearRatio(RollerConstants.GEAR_RATIO);
        // secondMotor.setMotorIdleMode(false);

        // Faster current updates (default is 10 Hz) so stalls are seen quickly.
        firstMotor.getMotor().getStatorCurrent().setUpdateFrequency(50);
        // secondMotor.getMotor().getStatorCurrent().setUpdateFrequency(50);
    }

    @Override
    public void update(RollersInputs inputs) {
        inputs.firstCurrentAmps = Math.abs(firstMotor.getMotor().getStatorCurrent().getValueAsDouble());
        // inputs.secondCurrentAmps = Math.abs(secondMotor.getMotor().getStatorCurrent().getValueAsDouble());
        inputs.firstVelocityRps = firstMotor.getVelocity();
        // inputs.secondVelocityRps = secondMotor.getVelocity();
    }

    @Override
    public void setDutyCycle(double dutyCycle) {
        firstMotor.setDutyCycle(dutyCycle);
        // secondMotor.setDutyCycle(dutyCycle);
    }
}
