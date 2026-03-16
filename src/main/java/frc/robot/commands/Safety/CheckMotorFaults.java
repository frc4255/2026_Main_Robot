package frc.robot.commands.Safety;

import java.util.function.BooleanSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.LEDs.LEDs;

/** Monitors motor faults and triggers ERROR LED state when a fault is reported. */
public class CheckMotorFaults extends Command {
    private final LEDs leds;
    private final BooleanSupplier faultSupplier;

    public CheckMotorFaults(LEDs leds, BooleanSupplier faultSupplier) {
        this.leds = leds;
        this.faultSupplier = faultSupplier;
        addRequirements(leds);
    }

    @Override
    public void execute() {
        if (faultSupplier.getAsBoolean()) {
            leds.setState(LEDState.ERROR);
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

