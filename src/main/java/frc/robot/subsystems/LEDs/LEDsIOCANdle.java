package frc.robot.subsystems.LEDs;

import com.ctre.phoenix6.configs.CANdleConfiguration;
import com.ctre.phoenix6.controls.EmptyAnimation;
import com.ctre.phoenix6.controls.LarsonAnimation;
import com.ctre.phoenix6.controls.RainbowAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.controls.StrobeAnimation;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.LarsonBounceValue;
import com.ctre.phoenix6.signals.RGBWColor;
import com.ctre.phoenix6.signals.StripTypeValue;

import frc.robot.Constants;

/**
 * CANdle implementation of the LED IO interface using Phoenix 6 LED API.
 * Drives a WS2812B strip through the CTRE CANdle controller.
 * Animations are sent once and run on the CANdle hardware until replaced.
 */
public class LEDsIOCANdle implements LEDsIO {
    private static final int CANDLE_ONBOARD_LED_COUNT = 8;

    private final CANdle candle;
    private final int startIndex;
    private final int endIndex;

    /** Track what we last commanded so we don't re-send identical requests every loop. */
    private String lastCommandKey = "";

    public LEDsIOCANdle() {
        candle = new CANdle(Constants.LEDs.CANDLE_ID);

        startIndex = CANDLE_ONBOARD_LED_COUNT;
        endIndex = CANDLE_ONBOARD_LED_COUNT + Constants.LEDs.LED_COUNT - 1;

        CANdleConfiguration config = new CANdleConfiguration();
        config.LED.StripType = StripTypeValue.GRB;
        config.LED.BrightnessScalar = 0.8;
        candle.getConfigurator().apply(config);
    }

    @Override
    public void setSolidColor(int r, int g, int b) {
        String key = "solid:" + r + "," + g + "," + b;
        if (key.equals(lastCommandKey)) return;
        lastCommandKey = key;
        // Stop any running slot-0 animation (Larson, Strobe, Rainbow) before applying a
        // static color. Without this, the CANdle's animation engine keeps running the old
        // animation on slot 0 and overrides the SolidColor command.
        candle.setControl(new EmptyAnimation(0));
        candle.setControl(
                new SolidColor(startIndex, endIndex)
                        .withColor(new RGBWColor(r, g, b)));
    }

    @Override
    public void setLarsonAnimation(int r, int g, int b, double speed) {
        String key = "larson:" + r + "," + g + "," + b + "," + speed;
        if (key.equals(lastCommandKey)) return;
        lastCommandKey = key;
        candle.setControl(
                new LarsonAnimation(startIndex, endIndex)
                        .withColor(new RGBWColor(r, g, b))
                        .withFrameRate(speed * 100.0)
                        .withSize(7)
                        .withBounceMode(LarsonBounceValue.Front)
                        .withSlot(0));
    }

    @Override
    public void setStrobeAnimation(int r, int g, int b, double speed) {
        String key = "strobe:" + r + "," + g + "," + b + "," + speed;
        if (key.equals(lastCommandKey)) return;
        lastCommandKey = key;
        candle.setControl(
                new StrobeAnimation(startIndex, endIndex)
                        .withColor(new RGBWColor(r, g, b))
                        .withFrameRate(1.0 / speed)
                        .withSlot(0));
    }

    @Override
    public void setRainbowAnimation(double speed) {
        String key = "rainbow:" + speed;
        if (key.equals(lastCommandKey)) return;
        lastCommandKey = key;
        candle.setControl(
                new RainbowAnimation(startIndex, endIndex)
                        .withBrightness(1.0)
                        .withFrameRate(speed * 100.0)
                        .withSlot(0));
    }

    @Override
    public void clear() {
        String key = "clear";
        if (key.equals(lastCommandKey)) return;
        lastCommandKey = key;
        candle.setControl(new EmptyAnimation(0));
        candle.setControl(
                new SolidColor(startIndex, endIndex)
                        .withColor(new RGBWColor(0, 0, 0)));
    }
}
