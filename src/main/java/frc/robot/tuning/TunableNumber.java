package frc.robot.tuning;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/**
 * A single tunable number published to and read from SmartDashboard / NetworkTables.
 *
 * <p>On construction the default value is pushed to the dashboard. Every call to {@link #get()}
 * reads the live value back, so changes made in AdvantageScope, Shuffleboard, or Glass take
 * effect immediately without a redeploy.
 *
 * <p>Usage:
 * <pre>
 *     TunableNumber kP = new TunableNumber("Flywheel/kP", 0.0);
 *     // In periodic():
 *     pid.setP(kP.get());
 * </pre>
 */
public class TunableNumber {
    private final String key;
    private double defaultValue;

    public TunableNumber(String dashboardKey, double defaultValue) {
        this.key = "Tuning/" + dashboardKey;
        this.defaultValue = defaultValue;
        SmartDashboard.putNumber(this.key, defaultValue);
    }

    /** Read the current dashboard value. Falls back to the default if the key is missing. */
    public double get() {
        return SmartDashboard.getNumber(key, defaultValue);
    }

    /** Check if the value has changed from the default. */
    public boolean hasChanged() {
        return Math.abs(get() - defaultValue) > 1e-9;
    }

    /** Programmatically set the value on the dashboard (used by TuningController). */
    public void set(double value) {
        SmartDashboard.putNumber(key, value);
    }

    /** Get the NT key for logging purposes. */
    public String getKey() {
        return key;
    }

    /** Reset to default value on dashboard. */
    public void reset() {
        SmartDashboard.putNumber(key, defaultValue);
    }
}
