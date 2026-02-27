package frc.robot.subsystems.LEDs;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;

/**
 * Lightweight LED facade. The IO layer can be expanded later; for now we simply track the desired
 * LED state so the supervisor can coordinate visual cues.
 */
public class LEDs extends SubsystemBase {
    private LEDState desiredState = LEDState.DISABLED;

    public void setState(LEDState state) {
        desiredState = state;
    }

    public LEDState getState() {
        return desiredState;
    }

    @Override
    public void periodic() {
        Logger.recordOutput("LEDs/State", desiredState.name());
    }
}
