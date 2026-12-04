package frc.util.MarinersController;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;

/** {@link MarinersMeasurements} read from CTRE status signals. All signals are refreshed together on every update. */
public class MarinersMeasurementsCTRE extends MarinersMeasurements {
    private final BaseStatusSignal[] signals;

    /**
     * Creates measurements from position and velocity signals; acceleration is calculated from the velocity.
     *
     * @param positionSignal the position signal (rotations)
     * @param velocitySignal the velocity signal (rotations per second)
     * @param gearRatio      the value every raw measurement is divided by
     */
    public MarinersMeasurementsCTRE(StatusSignal<Angle> positionSignal, StatusSignal<AngularVelocity> velocitySignal,
                                    double gearRatio) {
        super(
                positionSignal::getValueAsDouble,
                velocitySignal::getValueAsDouble,
                gearRatio
        );

        signals = new BaseStatusSignal[]{positionSignal, velocitySignal};
    }

    /**
     * Creates measurements from position, velocity and acceleration signals.
     *
     * @param positionSignal     the position signal (rotations)
     * @param velocitySignal     the velocity signal (rotations per second)
     * @param accelerationSignal the acceleration signal (rotations per second squared)
     * @param gearRatio          the value every raw measurement is divided by
     */
    public MarinersMeasurementsCTRE(StatusSignal<Angle> positionSignal, StatusSignal<AngularVelocity> velocitySignal,
                                    StatusSignal<AngularAcceleration> accelerationSignal, double gearRatio) {
        super(
                positionSignal::getValueAsDouble,
                velocitySignal::getValueAsDouble,
                accelerationSignal::getValueAsDouble,
                gearRatio
        );

        signals = new BaseStatusSignal[]{positionSignal, velocitySignal, accelerationSignal};
    }

    /**
     * Refreshes the CTRE signals, then reads them (see {@link MarinersMeasurements#update(double)}).
     *
     * @param dt seconds since the previous update
     */
    @Override
    public void update(double dt) {
        BaseStatusSignal.refreshAll(signals);

        super.update(dt);
    }
}
