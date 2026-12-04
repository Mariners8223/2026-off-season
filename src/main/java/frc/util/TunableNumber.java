package frc.util;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * A number that can be edited live from AdvantageScope (or any NetworkTables dashboard) while the robot runs.
 * <p>
 * It is published under "/Tuning/&lt;key&gt;" and logged under "NetworkInputs/Tuning/...", so it also works in
 * log replay. In AdvantageScope: connect to the robot, turn on Tuning Mode (the slider icon in the sidebar),
 * open the "Tuning" table and edit the number. Edits are lost when the robot code restarts.
 */
public class TunableNumber {
    private static final String ROOT = "/Tuning/";

    private final LoggedNetworkNumber number;
    private double lastSeenValue;

    /**
     * Creates the number and publishes it with its default value.
     *
     * @param key          the name under "/Tuning/" (for example "Intake/Open Fraction")
     * @param defaultValue the value used until someone edits it
     */
    public TunableNumber(String key, double defaultValue) {
        number = new LoggedNetworkNumber(ROOT + key, defaultValue);
        lastSeenValue = defaultValue;
    }

    /**
     * Reads the current value.
     *
     * @return the default value, or the last value typed in on the dashboard
     */
    public double get() {
        return number.get();
    }

    /**
     * Checks whether the value was edited since the last call. Call it at most once per loop.
     *
     * @return true the first time it is called after an edit, false otherwise
     */
    public boolean hasChanged() {
        double value = number.get();
        if (value != lastSeenValue) {
            lastSeenValue = value;
            return true;
        }
        return false;
    }
}
