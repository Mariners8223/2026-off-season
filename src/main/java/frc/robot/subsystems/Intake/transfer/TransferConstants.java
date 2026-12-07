package frc.robot.subsystems.Intake.transfer;

import frc.util.MarinersController.MarinersController.ControllerLocation;
import frc.util.MarinersController.MarinersSparkBase.MotorType;

/** The transfer (Spark Flex) and funnel (TalonFX) that move balls from the intake to the kicker. */
public final class TransferConstants {
    /** Both motors run at this (backwards at -DUTY_CYCLE). */
    public static final double DUTY_CYCLE = 0.3;

    public static final MotorType TRANSFER_MOTOR_TYPE = MotorType.SPARK_FLEX;
    public static final ControllerLocation TRANSFER_CONTROLLER_LOCATION = ControllerLocation.MOTOR;
    public static final int TRANSFER_MOTOR_ID = 23;
    public static final boolean IS_TRANSFER_BRUSHLESS = true;
    public static final boolean IS_TRANSFER_INVERTED = false;
    // Spark Flex: CURRENT_LIMIT is the normal (smart) limit, CURRENT_THRESHOLD the emergency cutoff. The cutoff must
    // be higher.
    public static final int TRANSFER_CURRENT_LIMIT = 60;
    public static final int TRANSFER_CURRENT_THRESHOLD = 80;

    public static final ControllerLocation FUNNEL_CONTROLLER_LOCATION = ControllerLocation.MOTOR;
    public static final int FUNNEL_MOTOR_ID = 17;
    public static final boolean IS_FUNNEL_INVERTED = true;
    /** TalonFX: stator current limit. */
    public static final int FUNNEL_CURRENT_LIMIT = 100;
    /** TalonFX: supply current limit. */
    public static final int FUNNEL_CURRENT_THRESHOLD = 80;

    private TransferConstants() {}
}
