package frc.robot.subsystems.Shooter.flywheel;

import static edu.wpi.first.units.Units.Volts;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * The shooter flywheel. {@link #setRPM} sets a target; {@link #periodic()} then sends the velocity setpoint every
 * loop with a feedforward that includes the acceleration from the previous setpoint.
 */
public class FlywheelSubsystem extends SubsystemBase {
    private final FlywheelIO io;
    private final FlywheelInputsAutoLogged inputs = new FlywheelInputsAutoLogged();

    /** 0 means stopped (no closed loop). */
    private double targetRPM = 0;

    /** The setpoint sent last loop, so the feedforward can add the acceleration term. */
    private double lastSetpointRps = 0;

    /** Creates the flywheel with the real hardware. */
    public FlywheelSubsystem() {
        io = new FlywheelIOReal();
    }

    /**
     * Sets the target speed. When starting from stopped, the feedforward ramps from the current speed.
     *
     * @param rpm the target speed (RPM); 0 or less stops the flywheel
     */
    public void setRPM(double rpm) {
        if (rpm <= 0) {
            stop();
            return;
        }
        if (targetRPM == 0) {
            lastSetpointRps = inputs.currentRPM / 60.0;
        }
        targetRPM = rpm;
    }

    /** Stops closed-loop control and sets 0 V (the flywheel coasts down). */
    public void stop() {
        targetRPM = 0;
        io.setVoltage(0);
    }

    /**
     * Checks whether the flywheel is ready to shoot.
     *
     * @return true if there is a target and the speed is within {@link FlywheelConstants#RPM_TOLERANCE} of it
     */
    public boolean atSpeed() {
        return targetRPM > 0 && Math.abs(inputs.currentRPM - targetRPM) < FlywheelConstants.RPM_TOLERANCE;
    }

    /** Reads and logs the inputs. While a target RPM is set, sends it to the motors with feedforward. */
    @Override
    public void periodic() {
        io.update(inputs);
        Logger.processInputs("Shooter/Flywheel", inputs);

        if (targetRPM > 0) {
            double setpointRps = targetRPM / 60.0;
            double ffVolts = FlywheelConstants.FEEDFORWARD.calculateWithVelocities(lastSetpointRps, setpointRps);
            lastSetpointRps = setpointRps;
            io.setRPS(setpointRps, ffVolts);
            Logger.recordOutput("Shooter/Flywheel/FFVolts", ffVolts);
        }

        // Lead motor speed in RPM (the motor's own "velocity" log is in rotations per second).
        Logger.recordOutput("Motors/Shooter/Lead flywheel Motor/RPM", inputs.currentRPM);
        Logger.recordOutput("Shooter/Flywheel/TargetRPM", targetRPM);
        Logger.recordOutput("Shooter/Flywheel/AtSpeed", atSpeed());
    }

    /**
     * Runs the flywheel open loop (used by SysId). Cancels the target speed.
     *
     * @param voltage the output
     */
    public void setVoltage(Voltage voltage) {
        targetRPM = 0;
        io.setVoltage(voltage.in(Volts));
    }
}
