package frc.robot.subsystems.LEDs;

import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

/**
 * LED subsystem that translates high-level LED states into hardware animations via the IO layer.
 * The Supervisor or UpdateLEDState command sets the desired state; this subsystem drives the
 * CANdle (or sim stub) accordingly.
 */
public class LEDs extends SubsystemBase {
    private final LEDsIO io;
    private LEDState desiredState = LEDState.DISABLED;

    public LEDs() {
        this(RobotBase.isReal() ? new LEDsIOCANdle() : new LEDsIOSim());
    }

    public LEDs(LEDsIO io) {
        this.io = io;
    }

    public void setState(LEDState state) {
        desiredState = state;
    }

    public LEDState getState() {
        return desiredState;
    }

    @Override
    public void periodic() {
        Logger.recordOutput("LEDs/State", desiredState.name());
        applyState(desiredState);
    }

    /** Map each LEDState to the appropriate hardware animation. */
    private void applyState(LEDState state) {
        switch (state) {
            case DISABLED_NO_DS -> io.setLarsonAnimation(255, 0, 0, 0.5);           // Red larson
            case DISABLED_DS_CONNECTED -> io.setLarsonAnimation(0, 255, 0, 0.5);    // Green larson
            case DISABLED -> io.setLarsonAnimation(255, 0, 0, 0.5);                 // Red larson (fallback)
            case IDLE -> io.setSolidColor(0, 255, 0);                                // Green solid
            case INTAKING -> io.setSolidColor(0, 255, 0);                            // Green solid
            case ALLIANCE_SHOOTING -> io.setStrobeAnimation(0, 255, 0, 0.1);        // Green strobe
            case SHUTTLE_ZONE -> io.setSolidColor(0, 0, 255);                        // Blue solid
            case SHUTTLE_SHOOTING -> io.setStrobeAnimation(0, 0, 255, 0.1);         // Blue strobe
            case SHUTTLE_MODE -> io.setSolidColor(0, 0, 255);                        // Blue solid
            case SPINNING_UP -> io.setStrobeAnimation(255, 165, 0, 0.2);            // Orange slow strobe
            case READY_TO_SHOOT -> io.setSolidColor(255, 165, 0);                    // Orange solid
            case SHOOTING -> io.setStrobeAnimation(0, 255, 0, 0.1);                 // Green strobe (fallback)
            case EJECTING -> io.setSolidColor(255, 0, 0);                            // Red solid
            case STOWED -> io.setSolidColor(40, 40, 40);                             // Dim white
            case AUTO -> io.setRainbowAnimation(0.7);                                // Rainbow
            case LOW_BATTERY -> io.setStrobeAnimation(255, 0, 0, 0.05);             // Red fast strobe
            case ERROR -> io.setSolidColor(255, 0, 0);                               // Red solid
        }
    }
}
