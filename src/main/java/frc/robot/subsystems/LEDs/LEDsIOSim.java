package frc.robot.subsystems.LEDs;

/**
 * Simulation stub for LEDs. No physical hardware to drive; state is tracked by the subsystem
 * and logged via AdvantageKit.
 */
public class LEDsIOSim implements LEDsIO {
    @Override
    public void setSolidColor(int r, int g, int b) {}

    @Override
    public void setLarsonAnimation(int r, int g, int b, double speed) {}

    @Override
    public void setStrobeAnimation(int r, int g, int b, double speed) {}

    @Override
    public void setRainbowAnimation(double speed) {}

    @Override
    public void clear() {}
}
