package frc.util.MarinersController;

import java.util.ArrayList;

import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/**
 * Runs every {@link MarinersController}: each motor gets its own Notifier thread that calls
 * {@link MarinersController#runController()}, and {@link #periodic()} logs every motor once per robot loop.
 * A singleton, created by the first motor.
 */
public class ControllerMaster extends SubsystemBase {

    /** How often (Hz) controllers that run their PID on the RIO are updated. */
    public static final double ON_RIO_CONTROLLER_HZ = 50;

    /** How often (Hz) controllers that run their PID on the motor are updated. */
    public static final double MOTOR_CONTROLLER_HZ = 50;

    private static ControllerMaster instance;

    private final ArrayList<MarinersController> controllers = new ArrayList<>();

    /** Kept so the Notifiers stay referenced for the whole run. */
    private final ArrayList<Notifier> notifiers = new ArrayList<>();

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
        notifiers.add(notifier);
        double runningHz = switch (location) {
            case MOTOR -> MOTOR_CONTROLLER_HZ;
            case RIO -> ON_RIO_CONTROLLER_HZ;
        };

        notifier.startPeriodic(1 / runningHz);

        return runningHz;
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
