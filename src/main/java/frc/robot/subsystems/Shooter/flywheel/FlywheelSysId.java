package frc.robot.subsystems.Shooter.flywheel;

import static edu.wpi.first.units.Units.Seconds;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Config;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Mechanism;

/**
 * SysId routine for the flywheel (finds KS / KV / KA). Bound to a button only when
 * {@link frc.robot.util.SysIdBindings#ENABLED} is true. The data comes from the AdvantageKit motor logs.
 */
public class FlywheelSysId {
    private final SysIdRoutine routine;

    /**
     * Creates the routine (default 1 V/s ramp and 7 V step, 20 s timeout).
     *
     * @param flywheel the flywheel to test
     */
    public FlywheelSysId(FlywheelSubsystem flywheel) {
        routine = new SysIdRoutine(
                new Config(
                        null, null, Seconds.of(20),
                        (state) -> Logger.recordOutput("Shooter/SYSID/State", state.toString())
                ),
                new Mechanism(
                        flywheel::setVoltage,
                        null,
                        flywheel
                )
        );
    }

    /**
     * Creates a quasistatic test (slow voltage ramp).
     *
     * @param direction forward or reverse
     * @return the test command
     */
    public Command getShooterQuasistatic(Direction direction) {
        return routine.quasistatic(direction);
    }

    /**
     * Creates a dynamic test (voltage step).
     *
     * @param direction forward or reverse
     * @return the test command
     */
    public Command getShooterDynamic(Direction direction) {
        return routine.dynamic(direction);
    }
}
