package frc.robot.subsystems.Shooter.kicker;

import java.util.function.DoubleSupplier;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Shooter.kicker.kickerIOInputsAutoLogged;
import frc.util.TunableNumber;

public class kickerSubsystem extends SubsystemBase {
    private final kickerIO io;
    private final kickerIOInputsAutoLogged inputs = new kickerIOInputsAutoLogged();
    private double targetRPM = 0;
    private final TunableNumber tuningRPM = new TunableNumber("Kicker/RPM", 0);
    public kickerSubsystem() {
        io = new kickerIOReal();
    }
    public void setRPM(double rpm) {
        if (rpm <= 0) {
            stop();
            return;
        }
        targetRPM = rpm;
    }
    /** Open loop, -1 to 1. Turns off RPM control so periodic() doesn't override it. */
    public void setDutyCycle(double dutyCycle) {
        targetRPM = 0;
        io.setDutyCycle(dutyCycle);
    }
    public void stop() {
        targetRPM = 0;
        io.setRPS(0, 0);  
    }
    public Command tuningCommand() {
        return startRun(
            () -> {
                tuningRPM.markSeen();
                stop();
            },
            () -> {
                if (tuningRPM.hasChanged()) {
                    setRPM(tuningRPM.get());
                }
            })
            .finallyDo(this::stop)
            .withName("Kicker Tuning");
    }
    @Override
    public void periodic() {
        io.update(inputs);
        Logger.processInputs("Shooter/Kicker", inputs);
        if (targetRPM > 0) {
            double setpointRps = targetRPM / 60.0;
            double ffVolts = kickerConstants.feedforward.calculateWithVelocities(setpointRps, setpointRps);
            io.setRPS(setpointRps, ffVolts);
            Logger.recordOutput("Shooter/Kicker/FFVolts", ffVolts);
        }
    }
    public boolean atSpeed() {
        return targetRPM > 0 && Math.abs(inputs.currentRPM - targetRPM) < kickerConstants.RPM_TRESHOLD;
    }
    public void setVoltage(double voltage) {
        targetRPM =0;
        io.setVolatge(voltage);
    }
}
