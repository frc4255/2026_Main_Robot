package frc.robot.commands.Background;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.Supervisor;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.LEDs.LEDs;

/**
 * Continuous LED state updater that mirrors the supervisor mode and error overrides. Highest
 * priority conditions are applied first.
 */
public class UpdateLEDState extends Command {
    private final LEDs leds;
    private final RobotState robotState;

    public UpdateLEDState(LEDs leds, RobotState robotState) {
        this.leds = leds;
        this.robotState = robotState;
        addRequirements(leds);
    }

    @Override
    public void execute() {
        LEDState state = LEDState.IDLE;

        if (!edu.wpi.first.wpilibj.RobotState.isEnabled()) {
            state = LEDState.DISABLED;
        } else {
            Supervisor.Mode mode = robotState.getSupervisorMode();
            switch (mode) {
                case EJECTING -> state = LEDState.EJECTING;
                case SHOOTING -> state = LEDState.SHOOTING;
                case INTAKING -> state = LEDState.INTAKING;
                case STOWED -> state = LEDState.STOWED;
                default -> state = LEDState.IDLE;
            }
        }

        if (robotState.getShuttleOverride() == RobotState.ShuttleOverride.FORCE_SHUTTLE) {
            state = LEDState.SHUTTLE_MODE;
        }

        leds.setState(state);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

