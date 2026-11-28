package frc.robot.subsystems.Intake.rackAndPinion;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.util.TunableNumber;
import frc.robot.subsystems.Intake.rackAndPinion.rackAndPinionConstants.rackAndPinionState;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;

public class rackAndPinionSubsystem extends SubsystemBase {
    rackAndPinionIO io;
    rackAndPinionInputsAutoLogged rackinputs = new rackAndPinionInputsAutoLogged();
    private final TunableNumber tuningDutyCycle = new TunableNumber("RackAndPinion/DutyCycle", 0);
    private final TunableNumber tuningPosition = new TunableNumber("RackAndPinion/Position Rotations", 0);
    private boolean isStalled = false;
    private boolean inPositionControl = false;
    
    public rackAndPinionSubsystem() {
        io = new rackAndPinionIOReal();
    }
    
    public void resetAngleEncoder(){
        io.resetAngleEncoder();
    }
    public void extend() {
        if (moveTo(rackAndPinionConstants.pinionRotation)) {
            rackAndPinionConstants.currentPinionState = rackAndPinionState.OPEN;
        }
    }
    public void extendTo(double position) {
        if (moveTo(position)) {
            rackAndPinionConstants.currentPinionState = rackAndPinionState.HALF;
        }
    }
    public void retract() {
        if (moveTo(0)) {
            rackAndPinionConstants.currentPinionState = rackAndPinionState.CLOSE;
        }
    }

    // After a stall the motor stays off and new targets are ignored until clearStall().
    private boolean moveTo(double position) {
        if (isStalled) {
            return false;
        }
        inPositionControl = true;
        io.extendTo(position);
        return true;
    }
    public void clearStall() {
        isStalled = false;
    }
    public boolean isStalled() {
        return isStalled;
    }

    public void setDutyCycle(double dutyCycle) {
        inPositionControl = false;
        io.setDutyCycle(dutyCycle);
    }

    public Command tuningCommand() {
        return startRun(
            () -> {
                tuningDutyCycle.markSeen();
                tuningPosition.markSeen();
                clearStall();
                stop();
            },
            () -> {
                if (tuningDutyCycle.hasChanged()) {
                    setDutyCycle(MathUtil.clamp(tuningDutyCycle.get(), -rackAndPinionConstants.MAX_PINION_POWER, rackAndPinionConstants.MAX_PINION_POWER));
                }
                if (tuningPosition.hasChanged()) {
                    moveTo(MathUtil.clamp(tuningPosition.get(), 0, rackAndPinionConstants.pinionRotation));
                }
            })
            .finallyDo(this::stop)
            .withName("RackAndPinion Tuning");
    }

    private void stop() {
        inPositionControl = false;
        io.stop();
    }

    @Override
    public void periodic() {
        io.update(rackinputs);
        Logger.processInputs("Intake/RackAndPinion", rackinputs);
        // Only while holding a position, so duty-cycle tuning isn't cut off.
        if (inPositionControl && rackinputs.currentStalled && !isStalled) {
            isStalled = true;
            stop();
        }
        Logger.recordOutput("Intake/RackAndPinion/Stalled", isStalled);
    }

    public boolean isCurrentStalled() {
        return rackinputs.currentStalled;
    }
    public boolean isJammed() {
        return rackinputs.currentStalled && !rackinputs.enchoderStalled;
    }
    public rackAndPinionConstants.rackAndPinionState rackAndPinionState() {
        return rackAndPinionConstants.currentPinionState;
    }


}