package frc.robot.subsystems.Shooter.kicker;

import frc.util.MarinersController.MarinersController.ControlMode;
import frc.util.MarinersController.MarinersSparkBase;

/** Two Spark Flex kicker motors: the front one follows the back one. Both coast when stopped. */
public class KickerIOReal implements KickerIO {
    private final MarinersSparkBase leadMotor;
    private final MarinersSparkBase followerMotor;

    /** Creates and configures both motors. */
    public KickerIOReal() {
        leadMotor = new MarinersSparkBase("Kicker/Back Motor", KickerConstants.CONTROLLER_LOCATION,
                KickerConstants.LEAD_MOTOR_ID, true, KickerConstants.MOTOR_TYPE);
        leadMotor.setMotorInverted(KickerConstants.IS_LEAD_INVERTED);
        leadMotor.setMotorIdleMode(false);
        leadMotor.setCurrentLimits(KickerConstants.CURRENT_LIMIT, KickerConstants.CURRENT_THRESHOLD);
        leadMotor.setPIDF(KickerConstants.PID);

        followerMotor = new MarinersSparkBase("Kicker/Front Motor", KickerConstants.CONTROLLER_LOCATION,
                KickerConstants.FOLLOWER_MOTOR_ID, true, KickerConstants.MOTOR_TYPE);
        followerMotor.setMotorIdleMode(false);
        followerMotor.setCurrentLimits(KickerConstants.CURRENT_LIMIT, KickerConstants.CURRENT_THRESHOLD);
        followerMotor.setMotorAsFollower(leadMotor, KickerConstants.IS_FOLLOWER_INVERTED_FROM_LEAD);
        followerMotor.setPIDF(KickerConstants.PID);
    }

    @Override
    public void setRPS(double setpointRps, double ffVolts) {
        leadMotor.setReference(setpointRps, ControlMode.Velocity, ffVolts);
    }

    @Override
    public void setDutyCycle(double dutyCycle) {
        leadMotor.setDutyCycle(dutyCycle);
    }

    @Override
    public void update(KickerIOInputs inputs) {
        inputs.currentRPM = leadMotor.getVelocity() * 60;
    }
}
