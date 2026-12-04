package frc.robot.subsystems.Intake.transfer;

import frc.util.MarinersController.MarinersSparkBase;
import frc.util.MarinersController.MarinersTalonFX;

/** The transfer Spark Flex and the funnel TalonFX. Both coast when stopped. */
public class TransferIOReal implements TransferIO {
    private final MarinersSparkBase transferMotor;
    private final MarinersTalonFX funnelMotor;

    /** Creates and configures both motors. */
    public TransferIOReal() {
        transferMotor = new MarinersSparkBase("transferMotor", TransferConstants.TRANSFER_CONTROLLER_LOCATION,
                TransferConstants.TRANSFER_MOTOR_ID, TransferConstants.IS_TRANSFER_BRUSHLESS,
                TransferConstants.TRANSFER_MOTOR_TYPE);
        transferMotor.setMotorInverted(TransferConstants.IS_TRANSFER_INVERTED);
        transferMotor.setMotorIdleMode(false);
        transferMotor.setCurrentLimits(TransferConstants.TRANSFER_CURRENT_LIMIT,
                TransferConstants.TRANSFER_CURRENT_THRESHOLD);

        funnelMotor = new MarinersTalonFX("funnelMotor", TransferConstants.FUNNEL_CONTROLLER_LOCATION,
                TransferConstants.FUNNEL_MOTOR_ID);
        funnelMotor.setMotorInverted(TransferConstants.IS_FUNNEL_INVERTED);
        funnelMotor.setMotorIdleMode(false);
        funnelMotor.setCurrentLimits(TransferConstants.FUNNEL_CURRENT_LIMIT, TransferConstants.FUNNEL_CURRENT_THRESHOLD);
    }

    @Override
    public void setDutyCycle(double dutyCycle) {
        transferMotor.setDutyCycle(dutyCycle);
        funnelMotor.setDutyCycle(dutyCycle);
    }
}
