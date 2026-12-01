package frc.robot.subsystems.Shooter.flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.util.TunableNumber;

import static edu.wpi.first.units.Units.Volts;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.units.measure.Voltage;

public class flyWheelsubsystem extends SubsystemBase {
    private final flyWheelIO io;
    private final flyWheelInputsAutoLogged inputs = new flyWheelInputsAutoLogged();
    private double targetRPM = 0; 
    private double lastSetpointRps = 0;
    private final TunableNumber tuningRPM = new TunableNumber("Flywheel/RPM", 0);

    public flyWheelsubsystem() {
        io = new flyWheelIOReal();
    }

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

    public void stop() {
        targetRPM = 0;
        io.setVoltage(0);
    }

    public boolean atSpeed() {
        return targetRPM > 0 && Math.abs(inputs.currentRPM - targetRPM) < flyWheelConstants.RPM_TOLERANCE;
    }

    /**
     * True while the flywheel is close enough to keep feeding (looser than atSpeed, so one ball
     * going through doesn't cut the feed). Feeding pauses when this goes false.
     */
    public boolean keepFeeding() {
        return targetRPM > 0 && inputs.currentRPM >= targetRPM * (1 - flyWheelConstants.FEED_DROP_FRACTION);
    }

    public double getCurrent() {
        return inputs.current;
    }

    /** The RPM typed into SmartDashboard (Tuning Flywheel RPM). Every shooting command uses this. */
    public double getDashboardRPM() {
        return tuningRPM.get();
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
            .withName("Flywheel Tuning");
    }

    @Override
    public void periodic() {
        io.update(inputs);
        Logger.processInputs("Shooter/Flywheel", inputs);

        if (targetRPM > 0) {
            double setpointRps = targetRPM / 60.0;
            double ffVolts = flyWheelConstants.feedforward.calculateWithVelocities(lastSetpointRps, setpointRps);
            lastSetpointRps = setpointRps;
            io.setRPS(setpointRps, ffVolts);
            Logger.recordOutput("Shooter/Flywheel/FFVolts", ffVolts);
        }
        Logger.recordOutput("Shooter/Flywheel/TargetRPM", targetRPM);
        Logger.recordOutput("Shooter/Flywheel/AtSpeed", atSpeed());
        Logger.recordOutput("Shooter/Flywheel/KeepFeeding", keepFeeding());
    }

    public void setVoltage(Voltage voltage) {
        targetRPM = 0;
        io.setVoltage(voltage.in(Volts));
    }

}
