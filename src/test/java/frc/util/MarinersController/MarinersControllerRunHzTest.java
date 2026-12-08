package frc.util.MarinersController;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.atomic.AtomicInteger;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.simulation.SimHooks;

/** A motor can run its controller at its own rate instead of the global one in {@link ControllerMaster}. */
class MarinersControllerRunHzTest {

    private MarinersSimMotor motor;

    /** How many times the motor's controller has run (counted on each position read). */
    private final AtomicInteger controllerRuns = new AtomicInteger();

    /** Starts the simulated HAL with time paused and makes a sim motor that counts its controller runs. */
    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();

        motor = new MarinersSimMotor("RunHzTest", DCMotor.getKrakenX60(1), 0.1, 0.01, 1, 1);
        motor.setMeasurements(new MarinersMeasurements(() -> {
            controllerRuns.incrementAndGet();
            return 0.0;
        }, () -> 0.0, () -> 0.0, 1));
    }

    /** Lets time run again. */
    @AfterEach
    void tearDown() {
        SimHooks.resumeTiming();
    }

    /**
     * Counts the controller runs over one simulated second.
     *
     * @return how many times the controller ran
     */
    private int runsInOneSecond() {
        controllerRuns.set(0);
        SimHooks.stepTiming(1.0);
        return controllerRuns.get();
    }

    /** A new motor runs at the global rate for its location (sim motors always run on the RIO). */
    @Test
    void startsAtTheGlobalRate() {
        assertEquals(ControllerMaster.ON_RIO_CONTROLLER_HZ, motor.getRunHz());
        assertEquals(ControllerMaster.ON_RIO_CONTROLLER_HZ, runsInOneSecond(), 1);
    }

    /** setRunHz changes both the reported rate and how often the Notifier really runs the controller. */
    @Test
    void setRunHzChangesTheNotifierRate() {
        motor.setRunHz(100);
        assertEquals(100, motor.getRunHz());
        assertEquals(100, runsInOneSecond(), 1);

        motor.setRunHz(20);
        assertEquals(20, motor.getRunHz());
        assertEquals(20, runsInOneSecond(), 1);
    }

    /** A rate that isn't a positive number is refused and the old rate is kept. */
    @Test
    void rejectsRatesThatAreNotPositive() {
        double before = motor.getRunHz();

        assertThrows(IllegalArgumentException.class, () -> motor.setRunHz(0));
        assertThrows(IllegalArgumentException.class, () -> motor.setRunHz(-10));
        assertThrows(IllegalArgumentException.class, () -> motor.setRunHz(Double.NaN));
        assertThrows(IllegalArgumentException.class, () -> motor.setRunHz(Double.POSITIVE_INFINITY));

        assertEquals(before, motor.getRunHz());
    }
}
