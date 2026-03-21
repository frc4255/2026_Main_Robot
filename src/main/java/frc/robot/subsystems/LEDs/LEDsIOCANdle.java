package frc.robot.subsystems.LEDs;

import com.ctre.phoenix.led.CANdle;
import com.ctre.phoenix.led.CANdleConfiguration;
import com.ctre.phoenix.led.CANdle.LEDStripType;
import com.ctre.phoenix.led.LarsonAnimation;
import com.ctre.phoenix.led.StrobeAnimation;
import com.ctre.phoenix.led.RainbowAnimation;

import frc.robot.Constants;

/**
 * CANdle implementation of the LED IO interface using Phoenix 5 LED API.
 * Drives a WS2812B strip through the CTRE CANdle controller.
 * Animations are sent once and run on the CANdle hardware until replaced.
 *
 * <p>Note: When CTRE releases Phoenix 6 CANdle support, migrate the imports to
 * {@code com.ctre.phoenix6.hardware.CANdle} and update the configuration calls.
 */
public class LEDsIOCANdle implements LEDsIO {
    private static final int CANDLE_ID = 0; // TODO: set to real CAN ID
    private final CANdle candle;
    private final int ledCount;

    /** Track what we last commanded so we don't re-send identical requests every loop. */
    private String lastCommandKey = "";

    public LEDsIOCANdle() {
        candle = new CANdle(CANDLE_ID);
        ledCount = Constants.LEDs.LED_COUNT;

        CANdleConfiguration config = new CANdleConfiguration();
        config.stripType = LEDStripType.GRB;
        config.brightnessScalar = 0.8;
        candle.configAllSettings(config);
    }

    @Override
    public void setSolidColor(int r, int g, int b) {
        String key = "solid:" + r + "," + g + "," + b;
        if (key.equals(lastCommandKey)) return;
        lastCommandKey = key;
        candle.clearAnimation(0);
        candle.setLEDs(r, g, b, 0, 0, ledCount);
    }

    @Override
    public void setLarsonAnimation(int r, int g, int b, double speed) {
        String key = "larson:" + r + "," + g + "," + b + "," + speed;
        if (key.equals(lastCommandKey)) return;
        lastCommandKey = key;
        candle.animate(
                new LarsonAnimation(r, g, b, 0, speed, ledCount, LarsonAnimation.BounceMode.Front, 7),
                0);
    }

    @Override
    public void setStrobeAnimation(int r, int g, int b, double speed) {
        String key = "strobe:" + r + "," + g + "," + b + "," + speed;
        if (key.equals(lastCommandKey)) return;
        lastCommandKey = key;
        candle.animate(new StrobeAnimation(r, g, b, 0, speed, ledCount), 0);
    }

    @Override
    public void setRainbowAnimation(double speed) {
        String key = "rainbow:" + speed;
        if (key.equals(lastCommandKey)) return;
        lastCommandKey = key;
        candle.animate(new RainbowAnimation(1.0, speed, ledCount), 0);
    }

    @Override
    public void clear() {
        String key = "clear";
        if (key.equals(lastCommandKey)) return;
        lastCommandKey = key;
        candle.clearAnimation(0);
        candle.setLEDs(0, 0, 0, 0, 0, ledCount);
    }
}
