package frc.util;

import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * A number you can type in from SmartDashboard (or Elastic / Shuffleboard) while the robot runs.
 * Key "Flywheel/RPM" shows up on SmartDashboard as a box named "Tuning Flywheel RPM" - type in it
 * (with View > Editable turned OFF) and press Enter.
 * The name is flat (spaces, no slashes) because SmartDashboard doesn't show plain numbers in sub-tables.
 * The value is also logged (under NetworkInputs/SmartDashboard/...) so it works with log replay.
 */
public class TunableNumber {
    private static final String ROOT = "/SmartDashboard/Tuning ";

    private final LoggedNetworkNumber number;
    private double lastSeenValue;

    public TunableNumber(String key, double defaultValue) {
        number = new LoggedNetworkNumber(ROOT + key.replace('/', ' '), defaultValue);
        lastSeenValue = defaultValue;
    }

    public double get() {
        return number.get();
    }

    /** True once each time someone edits the value. Call it once per loop. */
    public boolean hasChanged() {
        double value = number.get();
        if (value != lastSeenValue) {
            lastSeenValue = value;
            return true;
        }
        return false;
    }

    /** Forgets old edits, so only edits made after this call count as changes. */
    public void markSeen() {
        lastSeenValue = number.get();
    }
}
