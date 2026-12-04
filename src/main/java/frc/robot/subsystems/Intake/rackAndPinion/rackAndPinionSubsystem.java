package frc.robot.subsystems.Intake.rackAndPinion;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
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
    private final TunableNumber openFraction = new TunableNumber("Intake/Open Fraction", rackAndPinionConstants.OPEN_FRACTION);
    private final TunableNumber shootingCycleFraction =
        new TunableNumber("Intake/Shooting Cycle Fraction", rackAndPinionConstants.rackAndPinionCloseAmoutWhenShooting);

    /** Where the intake pulls back to while cycling during shooting: Shooting Cycle Fraction of the way in from open. */
    public double getShootingCyclePosition() {
        return getOpenPosition() * (1 - MathUtil.clamp(shootingCycleFraction.get(), 0, 1));
    }
    private boolean isStalled = false;
    private boolean inPositionControl = false;
    private double lastMoveStartTime = 0;

    public rackAndPinionSubsystem() {
        io = new rackAndPinionIOReal();
        resetAngleEncoder();
    }
    
    public void resetAngleEncoder(){
        io.resetAngleEncoder();
    }
    public void extend() {
        if (moveTo(getOpenPosition())) {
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

    private boolean moveTo(double position) {
        if (isStalled) {
            return false;
        }
        inPositionControl = true;
        lastMoveStartTime = Timer.getFPGATimestamp();
        io.extendTo(position);
        return true;
    }

    /** Where "open" is (rotations): OPEN_FRACTION (or its live dashboard value) of full travel. */
    public double getOpenPosition() {
        return MathUtil.clamp(openFraction.get(), 0, 1) * rackAndPinionConstants.pinionRotation;
    }

    /** Where the rack-and-pinion actually is (rotations; 0 = in, pinionRotation = full travel). */
    public double getPosition() {
        return rackinputs.PinionRotation;
    }

    /** True when the intake is really in (by the encoder), not just when it was last told to go in. */
    public boolean isClosed() {
        return Math.abs(getPosition()) < rackAndPinionConstants.CLOSED_TOLERANCE_ROTATIONS;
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
                    setDutyCycle(MathUtil.clamp(tuningDutyCycle.get(), -rackAndPinionConstants.MAX_PINION_DUTYCYCLE, rackAndPinionConstants.MAX_PINION_DUTYCYCLE));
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
        // Editing the open fraction live moves an open intake straight to the new spot, so it's easy to tune.
        if (openFraction.hasChanged() && inPositionControl
                && rackAndPinionConstants.currentPinionState == rackAndPinionState.OPEN) {
            extend();
        }
        // Ignore the current spike right after a new move starts (accelerating draws a lot of current),
        // otherwise a normal retract can count as a stall and stop halfway.
        boolean inStallGrace = Timer.getFPGATimestamp() - lastMoveStartTime < rackAndPinionConstants.STALL_GRACE_SECONDS;
        if (inPositionControl && !inStallGrace && rackinputs.currentStalled && !isStalled) {
            isStalled = true;
            stop();
        }
        Logger.recordOutput("Intake/RackAndPinion/Stalled", isStalled);
        Logger.recordOutput("Intake/RackAndPinion/Closed", isClosed());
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