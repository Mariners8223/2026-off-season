package frc.util.MarinersController;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;

import com.ctre.phoenix6.configs.TalonFXConfiguration;

import frc.robot.subsystems.Shooter.hood.HoodConstants;

/**
 * The Talon clamps every output between its reverse and forward peaks. The simulated mechanisms don't use the Talon
 * config, so this is the only check of it.
 */
class MarinersTalonFXPeakOutputTest {

    /**
     * The hood's limits (setMaxMinOutput(MAX_OUTPUT_VOLTS, -MAX_OUTPUT_VOLTS)). When PeakReverseVoltage was +MAX_OUTPUT_VOLTS, the
     * Talon turned every VoltageOut from the RIO position loop, 0 V included, into +9 V and the hood drove up to
     * its top soft limit when told to go to 0.
     */
    @Test
    void hoodPeaksAreSymmetric() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        MarinersTalonFX.applyPeakOutputs(config, HoodConstants.MAX_OUTPUT_VOLTS, -HoodConstants.MAX_OUTPUT_VOLTS);

        double volts = HoodConstants.MAX_OUTPUT_VOLTS; // 9 V
        assertAll(
                () -> assertEquals(volts, config.Voltage.PeakForwardVoltage, 1e-9),
                () -> assertEquals(-volts, config.Voltage.PeakReverseVoltage, 1e-9),
                () -> assertEquals(volts / 12, config.MotorOutput.PeakForwardDutyCycle, 1e-9),
                () -> assertEquals(-volts / 12, config.MotorOutput.PeakReverseDutyCycle, 1e-9));
    }

    /** The min's sign doesn't matter: it is always a reverse limit. */
    @Test
    void positiveMinIsStillAReverseLimit() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        MarinersTalonFX.applyPeakOutputs(config, 6, 4);

        assertAll(
                () -> assertEquals(6, config.Voltage.PeakForwardVoltage, 1e-9),
                () -> assertEquals(-4, config.Voltage.PeakReverseVoltage, 1e-9),
                () -> assertEquals(-4.0 / 12, config.MotorOutput.PeakReverseDutyCycle, 1e-9));
    }
}
