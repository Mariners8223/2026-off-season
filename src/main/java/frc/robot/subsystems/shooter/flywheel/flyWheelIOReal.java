package frc.robot.subsystems.Shooter.flywheel;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import frc.util.MarinersController.MarinersTalonFX;
import frc.util.MarinersController.MarinersController.ControlMode;

public class flyWheelIOReal implements flyWheelIO {
    private final MarinersTalonFX leadFlyWheel;
    private final MarinersTalonFX followFlyWheel;
    // kS + kV * v + kA * a (volts), v in flywheel rotations per second
    private final SimpleMotorFeedforward feedforward =
        new SimpleMotorFeedforward(flyWheelConstants.KS, flyWheelConstants.KV, flyWheelConstants.KA);
    // setpoint from the last call (rotations per second), used to get the acceleration for kA
    private double lastSetpointRPS = 0;

    public flyWheelIOReal() {
        leadFlyWheel = new MarinersTalonFX("Shooter/Lead flywheel Motor", flyWheelConstants.CONTROLLER_LOCATION, flyWheelConstants.MOTOR_ID);
        leadFlyWheel.setCurrentLimits(flyWheelConstants.CURRENT_LIMIT, flyWheelConstants.CURRENT_THRESHOLD);
        leadFlyWheel.setMotorInverted(flyWheelConstants.IS_INVERTED);
        leadFlyWheel.getMeasurements().setGearRatio(flyWheelConstants.GEAR_RATIO);
        leadFlyWheel.setPIDF(flyWheelConstants.PID); // PID only, kS/kV/kA are added in setRPM
        leadFlyWheel.setMotorIdleMode(false);
        followFlyWheel = new MarinersTalonFX("Shooter/Follow flywheel Motor", flyWheelConstants.CONTROLLER_LOCATION, flyWheelConstants.SEC_MOTOR_ID);
        followFlyWheel.setCurrentLimits(flyWheelConstants.CURRENT_LIMIT, flyWheelConstants.CURRENT_THRESHOLD);
        followFlyWheel.getMeasurements().setGearRatio(flyWheelConstants.GEAR_RATIO);
        followFlyWheel.setMotorAsFollower(leadFlyWheel, flyWheelConstants.IS_FOLLOWER_INVERTED_FROM_LEAD);
        followFlyWheel.setPIDF(flyWheelConstants.PID);
        followFlyWheel.setMotorIdleMode(false);
    }

    /** Recalculates the kS/kV/kA feedforward every time it is called (the subsystem calls it every loop). */
    @Override
    public void setRPM(double RPM) {
        double setpointRPS = RPM / 60.0;
        double ffVolts = feedforward.calculateWithVelocities(lastSetpointRPS, setpointRPS);
        lastSetpointRPS = setpointRPS;
        leadFlyWheel.setReference(setpointRPS, ControlMode.Velocity, ffVolts);
        Logger.recordOutput("Shooter/Flywheel/FeedForwardVolts", ffVolts);
    }

    @Override
    public void update(flyWheelInputs inputs) {
        inputs.currentRPM = leadFlyWheel.getVelocity() * 60.0;
        inputs.current = flyWheelConstants.getCurrent(leadFlyWheel);
    }
    @Override
    public void setVoltage(double volts) {
        lastSetpointRPS = leadFlyWheel.getVelocity(); // next setRPM accelerates from the real speed
        leadFlyWheel.setVoltage(volts);
    }
    @Override
    public void setDutyCycle(double dutyCycle) {
        lastSetpointRPS = leadFlyWheel.getVelocity();
        leadFlyWheel.setDutyCycle(dutyCycle);
    }
}
