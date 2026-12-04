package frc.robot.util;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.Shooter.flywheel.FlywheelSysId;

/**
 * SysId button bindings, kept out of RobotContainer. Set {@link #ENABLED} to true to use them: holding circle then
 * runs all four flywheel SysId tests in a row (circle also feeds and X-locks, so don't drive with it on).
 */
public final class SysIdBindings {
    /** Turn on to bind SysId to the controller. Leave off for normal driving. */
    public static final boolean ENABLED = false;

    private SysIdBindings() {}

    /**
     * Binds the flywheel SysId tests to circle, if {@link #ENABLED}.
     *
     * @param controller the driver controller
     * @param flywheel   the flywheel SysId routine
     */
    public static void configure(CommandPS5Controller controller, FlywheelSysId flywheel) {
        if (!ENABLED) {
            return;
        }

        controller.circle().whileTrue(
                new SequentialCommandGroup(
                        flywheel.getShooterDynamic(Direction.kForward),
                        flywheel.getShooterDynamic(Direction.kReverse),
                        flywheel.getShooterQuasistatic(Direction.kForward),
                        flywheel.getShooterQuasistatic(Direction.kReverse)));
    }
}
