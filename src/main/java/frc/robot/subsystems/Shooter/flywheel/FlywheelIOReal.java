package frc.robot.subsystems.Shooter.flywheel;

import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.MarinersController.MarinersTalonFX;

/** Two TalonFX flywheel motors: the follower copies the lead (spinning opposite). Both coast when stopped. */
public class FlywheelIOReal implements FlywheelIO {
    private final MarinersTalonFX leadMotor;
    private final MarinersTalonFX followerMotor;

    /** Creates and configures both motors. */
    public FlywheelIOReal() {
        leadMotor = new MarinersTalonFX("Shooter/Lead flywheel Motor", FlywheelConstants.CONTROLLER_LOCATION,
                FlywheelConstants.LEAD_MOTOR_ID);
        leadMotor.setCurrentLimits(FlywheelConstants.CURRENT_LIMIT, FlywheelConstants.CURRENT_THRESHOLD);
        leadMotor.setMotorInverted(FlywheelConstants.IS_INVERTED);
        leadMotor.getMeasurements().setGearRatio(FlywheelConstants.GEAR_RATIO);
        leadMotor.setPIDF(FlywheelConstants.PID);
        leadMotor.setMotorIdleMode(false);

        followerMotor = new MarinersTalonFX("Shooter/Follow flywheel Motor", FlywheelConstants.CONTROLLER_LOCATION,
                FlywheelConstants.FOLLOWER_MOTOR_ID);
        followerMotor.setCurrentLimits(FlywheelConstants.CURRENT_LIMIT, FlywheelConstants.CURRENT_THRESHOLD);
        followerMotor.getMeasurements().setGearRatio(FlywheelConstants.GEAR_RATIO);
        followerMotor.setMotorAsFollower(leadMotor, FlywheelConstants.IS_FOLLOWER_INVERTED_FROM_LEAD);
        followerMotor.setMotorIdleMode(false);
    }

    @Override
    public void setRPS(double setpointRps, double ffVolts) {
        leadMotor.setReference(setpointRps, ControlMode.Velocity, ffVolts);
    }

    @Override
    public void update(FlywheelInputs inputs) {
        inputs.currentRPM = leadMotor.getVelocity() * 60.0;
        inputs.current = Math.abs(leadMotor.getMotor().getStatorCurrent().getValueAsDouble());
    }

    @Override
    public void setVoltage(double volts) {
        leadMotor.setVoltage(volts);
    }
}
