package frc.robot.subsystems.Intake.Rollers;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/** The intake rollers (pull balls in). Also detects when a roller is stuck. */
public class Rollers extends SubsystemBase {
    private final RollersIO io;
    private final RollersInputsAutoLogged inputs = new RollersInputsAutoLogged();
    private final Debouncer stallDebouncer =
            new Debouncer(RollerConstants.STALL_DEBOUNCE_SECONDS, DebounceType.kRising);
    private boolean stalled = false;

    /** Creates the rollers with the real hardware. */
    public Rollers() {
        io = new RollersIOReal();
    }

    /** Reads and logs the inputs and updates the stall check. */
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

    /**
     * Checks whether a roller is stuck.
     *
     * @return true when a roller has had high current and almost no speed for STALL_DEBOUNCE_SECONDS
     */
    public boolean isStalled() {
        return stalled;
    }

    /**
     * Runs both rollers open loop.
     *
     * @param dutyCycle the output, -1 to 1 (positive = intake)
     */
    public void setDutyCycle(double dutyCycle) {
        io.setDutyCycle(dutyCycle);
    }

    /** Stops both rollers (0 duty cycle, they coast). */
    public void stopMotor() {
        io.setDutyCycle(0);
    }
}
