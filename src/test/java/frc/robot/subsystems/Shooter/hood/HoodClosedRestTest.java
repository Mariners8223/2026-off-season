package frc.robot.subsystems.Shooter.hood;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * The hood stops pushing into its hard stop once it has settled closed (HoodSubsystem's closed rest), and goes back to
 * the position PID when it is pushed open or sent somewhere else.
 */
class HoodClosedRestTest {

    /** A hood that sits wherever the test puts it, and counts what the subsystem asked for. */
    private static class FakeHoodIO implements HoodIO {
        double position = 0;
        double velocity = 0;
        int positionRequests = 0;
        int stops = 0;
        double lastTarget = Double.NaN;

        @Override
        public void setSoftLimitsEnabled(boolean enabled) {}

        @Override
        public void resetAngleEncoder() {}

        @Override
        public void openToPosition(double openPosition) {
            positionRequests++;
            lastTarget = openPosition;
        }

        @Override
        public void update(HoodIOInputs inputs) {
            inputs.hoodOpen = position;
            inputs.hoodVelocity = velocity;
        }

        @Override
        public void setDutyCycle(double dutyCycle) {}

        @Override
        public void stop() {
            stops++;
        }
    }

    private FakeHoodIO io;
    private HoodSubsystem hood;

    /** Starts the simulated HAL with time paused and the robot enabled, and makes a hood with a fake IO. */
    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(500, 0));
        SimHooks.pauseTiming();
        setEnabled(true);
        io = new FakeHoodIO();
        hood = new HoodSubsystem(io);
    }

    /** Lets time run again and forgets the hood subsystem. */
    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        SimHooks.resumeTiming();
    }

    /**
     * Enables or disables the simulated robot.
     *
     * @param enabled true to enable
     */
    private static void setEnabled(boolean enabled) {
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
    }

    /**
     * Runs robot loops: periodic(), then what a closed-hood shot command does every loop (openToPercent).
     *
     * @param seconds how long to run (20 ms loops)
     * @param percent the hood opening the "command" asks for every loop
     */
    private void runLoops(double seconds, double percent) {
        for (int i = 0; i < Math.round(seconds / 0.02); i++) {
            hood.periodic();
            hood.openToPercent(percent);
            SimHooks.stepTiming(0.02);
        }
    }

    @Test
    void settledClosedHoodStopsPushing() {
        io.position = 0.018; // where the hood ends up on its hard stop after a full open and close

        runLoops(0.1, 0);
        assertEquals(0, io.stops, "still settling");
        assertEquals(0, io.lastTarget);

        runLoops(0.5, 0);
        assertEquals(1, io.stops, "stopped once settled");
        int requestsWhenStopped = io.positionRequests;

        runLoops(2, 0);
        assertEquals(1, io.stops);
        assertEquals(requestsWhenStopped, io.positionRequests, "the command calling openToPercent(0) doesn't restart the PID");
    }

    @Test
    void pushedOpenGoesBackToThePid() {
        io.position = 0.018;
        runLoops(0.6, 0);
        assertEquals(1, io.stops);
        int requestsWhenStopped = io.positionRequests;

        io.position = 0.018 + HoodConstants.AT_ANGLE_TOLERANCE_HOOD_ROTATIONS + 0.001;
        runLoops(0.02, 0);
        assertTrue(io.positionRequests > requestsWhenStopped, "PID pulls it back");
        assertEquals(0, io.lastTarget);

        io.position = 0.018; // pulled back
        runLoops(0.1, 0);
        assertEquals(1, io.stops, "gets the settle time again before resting");
        runLoops(0.5, 0);
        assertEquals(2, io.stops);
    }

    @Test
    void movingHoodDoesNotRest() {
        io.position = 0.02;
        io.velocity = 0.05;
        runLoops(1, 0);
        assertEquals(0, io.stops);
    }

    @Test
    void openTargetNeverRestsAndLeavesRestRightAway() {
        io.position = 0.018;
        runLoops(0.6, 0);
        assertEquals(1, io.stops);

        hood.openToPercent(0.5);
        assertEquals(0.5 * HoodConstants.MAX_OPEN_HOOD_ROTATIONS, io.lastTarget, 1e-9);

        runLoops(1, 0.5); // the hood hasn't moved yet (fake IO), still below the rest band
        assertEquals(1, io.stops, "an open target is never left without the PID");
    }

    @Test
    void openLoopControlIsLeftAlone() {
        io.position = 0.01;
        for (int i = 0; i < 50; i++) {
            hood.periodic();
            hood.setDutyCycle(-HoodConstants.HOMING_DUTY_CYCLE); // homing
            SimHooks.stepTiming(0.02);
        }
        assertEquals(0, io.stops);
        assertEquals(0, io.positionRequests);
    }

    @Test
    void disableForgetsTheRestAndWaitsForACommand() {
        io.position = 0.018;
        runLoops(0.6, 0);
        assertEquals(1, io.stops);

        setEnabled(false);
        hood.periodic();
        setEnabled(true);

        int requests = io.positionRequests;
        io.position = 0.03; // moved while disabled
        for (int i = 0; i < 50; i++) {
            hood.periodic();
            SimHooks.stepTiming(0.02);
        }
        assertEquals(requests, io.positionRequests, "nothing moves the hood until a command asks");
        assertEquals(1, io.stops);
    }
}
