package frc.robot.subsystems.Shooter.flywheel;

import java.util.function.DoubleSupplier;


import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.Shooter.flywheel.flyWheelInputsAutoLogged;
import frc.util.TunableNumber;

import static edu.wpi.first.units.Units.Volts;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.units.measure.Voltage;

public class flyWheelsubsystem extends SubsystemBase {
    private final flyWheelIO io;
    private final flyWheelInputsAutoLogged inputs = new flyWheelInputsAutoLogged();
    private double targetRPM = 0;
    private boolean velocityControl = false; // true while running closed loop on targetRPM
    private final TunableNumber tuningDutyCycle = new TunableNumber("Flywheel/DutyCycle", 0);
    private final TunableNumber tuningRPM = new TunableNumber("Flywheel/RPM", 0);


    public flyWheelsubsystem() {
        io = new flyWheelIOReal();
    }
    public void setRPMFromDistance(double distanceToHub) {
        setRPM(flyWheelConstants.getRPM(distanceToHub));
    }

    public void setRPM(double rpm) {
        targetRPM = rpm;
        velocityControl = true;
        io.setRPM(targetRPM);
    }

    public void stop() {
        targetRPM = 0;
        velocityControl = false;
        io.setVoltage(0);
    }

    public boolean atSpeed() {
        return targetRPM > 0 && Math.abs(inputs.currentRPM - targetRPM) < flyWheelConstants.RPM_TOLERANCE;
    }
    public double getCurrent() {
        return inputs.current;
    }

    /**
     * Test mode: drive the flywheel from AdvantageScope (/Tuning/Flywheel/...).
     * Editing DutyCycle runs open loop, editing RPM runs the velocity PID at that RPM (0 = stop).
     */
    public Command tuningCommand() {
        return startRun(
            () -> {
                tuningDutyCycle.markSeen();
                tuningRPM.markSeen();
                stop();
            },
            () -> {
                if (tuningDutyCycle.hasChanged()) {
                    targetRPM = 0;
                    velocityControl = false;
                    io.setDutyCycle(MathUtil.clamp(tuningDutyCycle.get(), -1, 1));
                }
                if (tuningRPM.hasChanged()) {
                    if (tuningRPM.get() == 0) {
                        stop();
                    } else {
                        setRPM(tuningRPM.get());
                    }
                }
            })
            .finallyDo(this::stop)
            .withName("Flywheel Tuning");
    }

    @Override
    public void periodic() {
        io.update(inputs);
        Logger.processInputs("Shooter/Flywheel", inputs);
        // re-send the setpoint every loop so the feedforward is recalculated every time
        if (velocityControl) {
            io.setRPM(targetRPM);
        }
        Logger.recordOutput("Shooter/Flywheel/TargetRPM", targetRPM);
        Logger.recordOutput("Shooter/Flywheel/AtSpeed", atSpeed());
    }
    public void setVoltage(Voltage voltage) {
        targetRPM = 0;
        velocityControl = false;
        io.setVoltage(voltage.in(Volts));
    }
}
