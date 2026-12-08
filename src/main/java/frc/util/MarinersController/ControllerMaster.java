package frc.util.MarinersController;

import java.util.ArrayList;
import java.util.HashMap;

import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Runs every {@link MarinersController}: each motor gets its own Notifier thread that calls
 * {@link MarinersController#runController()}, and {@link #periodic()} logs every motor once per robot loop.
 * A singleton, created by the first motor.
 * <p>
 * The two rates below are only the defaults: one motor can run faster or slower with
 * {@link MarinersController#setRunHz(double)}.
 */
public class ControllerMaster extends SubsystemBase {

    /** How often (Hz) controllers that run their PID on the RIO are updated. */
    public static final double ON_RIO_CONTROLLER_HZ = 50;

    /** How often (Hz) controllers that run their PID on the motor are updated. */
    public static final double MOTOR_CONTROLLER_HZ = 50;

    private static ControllerMaster instance;

    private final ArrayList<MarinersController> controllers = new ArrayList<>();

    /** Each motor's Notifier, kept so it stays referenced for the whole run and its rate can be changed. */
    private final HashMap<MarinersController, Notifier> notifiers = new HashMap<>();

    /**
     * Gets the single ControllerMaster, creating it the first time.
     *
     * @return the ControllerMaster
     */
    public static ControllerMaster getInstance() {
        if (instance == null) {
            instance = new ControllerMaster();
        }
        return instance;
    }

    private ControllerMaster() {}

    /**
     * Registers a motor and starts a Notifier that runs its controller.
     *
     * @param controller the motor
     * @param location   where the motor's PID runs (decides the Notifier rate)
     * @return the rate (Hz) the controller will run at
     */
    public double addController(MarinersController controller, MarinersController.ControllerLocation location) {
        controllers.add(controller);
        Notifier notifier = new Notifier(controller::runController);
        notifier.setName(controller.name + " Notifier");
        notifiers.put(controller, notifier);
        double runningHz = switch (location) {
            case MOTOR -> MOTOR_CONTROLLER_HZ;
            case RIO -> ON_RIO_CONTROLLER_HZ;
        };

        notifier.startPeriodic(1 / runningHz);

        return runningHz;
    }

    /**
     * Restarts a motor's Notifier at a new rate. Called by {@link MarinersController#setRunHz(double)}, which also
     * updates the motor's own copy of the rate.
     *
     * @param controller a motor registered with {@link #addController}
     * @param hz         the new rate (Hz)
     * @throws IllegalArgumentException if the motor was never registered
     */
    void setControllerHz(MarinersController controller, double hz) {
        Notifier notifier = notifiers.get(controller);
        if (notifier == null) {
            throw new IllegalArgumentException(controller.name + " is not registered with the ControllerMaster");
        }

        notifier.startPeriodic(1 / hz);
    }

    /** Logs every motor (and stops them while disabled) and shows new motor error alerts. Runs every robot loop. */
    @Override
    public void periodic() {
        for (MarinersController controller : controllers) {
            controller.update();
        }
        MarinersController.publishAlerts();
    }
}
