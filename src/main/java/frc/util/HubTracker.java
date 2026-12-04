package frc.util;

import static edu.wpi.first.units.Units.Seconds;

import java.util.Optional;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

/**
 * Tracks the 2026 match "shifts" and whether each alliance's hub is active right now.
 * <p>
 * The hub is active for both alliances in auto, transition and endgame. In between, the alliance that won auto
 * and the one that lost take turns (the auto winner comes from the FMS game-specific message).
 */
public class HubTracker {

    /**
     * Finds the shift the match is in now.
     *
     * @return the current {@link Shift}, or empty when disabled or between auto and teleop
     */
    public static Optional<Shift> getCurrentShift() {
        double matchTime = getMatchTime();
        if (matchTime < 0) return Optional.empty();

        for (Shift shift : Shift.values()) {
            if (matchTime < shift.endTime) {
                return Optional.of(shift);
            }
        }
        return Optional.empty();
    }

    /**
     * Calculates how long is left in the current shift.
     *
     * @return the time left in the current shift, or empty when disabled or between auto and teleop
     */
    public static Optional<Time> timeRemainingInCurrentShift() {
        return getCurrentShift().map(shift -> Seconds.of(shift.endTime - getMatchTime()));
    }

    /**
     * Checks whether an alliance's hub is active during a given shift.
     *
     * @param alliance the alliance to check
     * @param shift    the shift to check
     * @return true if that alliance's hub is active in that shift
     */
    public static boolean isActive(Alliance alliance, Shift shift) {
        Optional<Alliance> autoWinner = getAutoWinner();
        switch (shift.activeType) {
            case BOTH:
                return true;
            case AUTO_WINNER:
                return autoWinner.isPresent() && autoWinner.get() == alliance;
            case AUTO_LOSER:
                return autoWinner.isPresent() && autoWinner.get() != alliance;
            default:
                return false;
        }
    }

    /**
     * Checks whether an alliance's hub is active right now.
     *
     * @param alliance the alliance to check
     * @return true if that alliance's hub is active in the current shift, false when disabled or between auto and teleop
     */
    public static boolean isActive(Alliance alliance) {
        Optional<Shift> currentShift = getCurrentShift();
        return currentShift.isPresent() && isActive(alliance, currentShift.get());
    }

    /**
     * Reads which alliance won auto from the FMS / Driver Station game-specific message ('B' or 'R').
     *
     * @return Blue for 'B', otherwise Red (also Red when there is no message yet)
     */
    public static Optional<Alliance> getAutoWinner() {
        String message = DriverStation.getGameSpecificMessage();
        char firstChar = message.length() > 0 ? message.charAt(0) : ' ';
        switch (firstChar) {
            case 'B':
                return Optional.of(Alliance.Blue);
            case 'R':
                return Optional.of(Alliance.Red);
            default:
                return Optional.of(Alliance.Red);
        }
    }

    /**
     * Converts the Driver Station's count-down match time into time since the start of the match.
     *
     * @return seconds since the match started (0 to 160), or a negative number when the match isn't running
     *         or is between auto and teleop
     */
    public static double getMatchTime() {
        if (DriverStation.isAutonomous()) {
            if (DriverStation.getMatchTime() < 0) return DriverStation.getMatchTime();
            return 20 - DriverStation.getMatchTime();
        } else if (DriverStation.isTeleop()) {
            if (DriverStation.getMatchTime() < 0) return DriverStation.getMatchTime();
            return 160 - DriverStation.getMatchTime();
        }
        return -1;
    }

    /**
     * A part of the match. Times are seconds since the match started.
     * <ul>
     * <li>{@link #AUTO} 0-20</li>
     * <li>{@link #TRANSITION} 20-30</li>
     * <li>{@link #INACTIVE_1} 30-55</li>
     * <li>{@link #ACTIVE_1} 55-80</li>
     * <li>{@link #INACTIVE_2} 80-105</li>
     * <li>{@link #ACTIVE_2} 105-130</li>
     * <li>{@link #ENDGAME} 130-160</li>
     * </ul>
     */
    public enum Shift {
        AUTO(0, 20, ActiveType.BOTH),
        TRANSITION(20, 30, ActiveType.BOTH),
        INACTIVE_1(30, 55, ActiveType.AUTO_LOSER),
        ACTIVE_1(55, 80, ActiveType.AUTO_WINNER),
        INACTIVE_2(80, 105, ActiveType.AUTO_LOSER),
        ACTIVE_2(105, 130, ActiveType.AUTO_WINNER),
        ENDGAME(130, 160, ActiveType.BOTH);

        final int startTime;
        final int endTime;
        final ActiveType activeType;

        /**
         * @param startTime  when the shift starts (seconds since the match started)
         * @param endTime    when the shift ends (seconds since the match started)
         * @param activeType whose hub is active during the shift
         */
        Shift(int startTime, int endTime, ActiveType activeType) {
            this.startTime = startTime;
            this.endTime = endTime;
            this.activeType = activeType;
        }
    }

    /** Whose hub is active during a shift. */
    private enum ActiveType {
        BOTH,
        AUTO_WINNER,
        AUTO_LOSER
    }
}
