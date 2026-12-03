package frc.robot.util;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.subsystems.Shooter.flywheel.flyWheelSysID;

/**
 * SysId button bindings, kept out of RobotContainer.
 * Set ENABLED to true to run them: holding circle runs all four flywheel SysId tests in a row.
 * (Kicker SysId is commented out in KickerSysid.java; add it here once that class is back.)
 */
public final class SysIdBindings {
    /** Turn on to bind SysId to the controller. Leave off for normal driving. */
    public static final boolean ENABLED = false;

    private SysIdBindings() {}

    public static void configure(CommandPS5Controller controller, flyWheelSysID flywheel) {
        if (!ENABLED) {
            return;
        }

        controller.circle().whileTrue(
            new SequentialCommandGroup(
                flywheel.getShooterDynamic(Direction.kForward),
                flywheel.getShooterDynamic(Direction.kReverse),
                flywheel.getShooterQuasistatic(Direction.kForward),
                flywheel.getShooterQuasistatic(Direction.kReverse)
            )
        );
    }
}
