package frc.robot.subsystems.LEDs;

/**
 * Hardware abstraction for addressable LED control. Implementations drive the physical strip
 * (CANdle, AddressableLED, etc.) while the subsystem decides what pattern to display.
 */
public interface LEDsIO {
    /** Set the entire strip to a solid color. */
    void setSolidColor(int r, int g, int b);

    /** Run a larson (bouncing) animation in the given color. */
    void setLarsonAnimation(int r, int g, int b, double speed);

    /** Run a strobe (flashing) animation in the given color. */
    void setStrobeAnimation(int r, int g, int b, double speed);

    /** Run a rainbow animation across the strip. */
    void setRainbowAnimation(double speed);

    /** Turn off all LEDs. */
    void clear();
}
