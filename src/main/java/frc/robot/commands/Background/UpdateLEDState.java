package frc.robot.commands.Background;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.Supervisor;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.LEDs.LEDs;

/**
 * Continuous LED state updater that mirrors the supervisor mode, zone awareness, and DS
 * connection status. Highest priority conditions are applied first.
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
        // Highest priority: safety overrides — applied regardless of robot mode
        if (robotState.isMotorFault()) {
            leds.setState(LEDState.ERROR);
            return;
        }
        if (robotState.isLowBattery()) {
            leds.setState(LEDState.LOW_BATTERY);
            return;
        }

        LEDState state;

        if (!edu.wpi.first.wpilibj.RobotState.isEnabled()) {
            // Disabled — differentiate by DS connection
            if (DriverStation.isDSAttached()) {
                state = LEDState.DISABLED_DS_CONNECTED;
            } else {
                state = LEDState.DISABLED_NO_DS;
            }
        } else if (edu.wpi.first.wpilibj.RobotState.isAutonomous()) {
            // Autonomous — rainbow
            state = LEDState.AUTO;
        } else {
            // Teleop — derive from supervisor mode and zone
            Supervisor.Mode mode = robotState.getSupervisorMode();
            boolean inShuttleZone = robotState.isInNeutralZone();

            switch (mode) {
                case EJECTING -> state = LEDState.EJECTING;
                case SHOOTING -> {
                    // Show spinning-up until flywheel is at speed, then differentiate by zone
                    if (!robotState.isFlywheelReady()) {
                        state = LEDState.SPINNING_UP;
                    } else {
                        state = inShuttleZone ? LEDState.SHUTTLE_SHOOTING : LEDState.ALLIANCE_SHOOTING;
                    }
                }
                case INTAKING -> state = LEDState.INTAKING;
                case STOWED -> state = LEDState.STOWED;
                default -> {
                    // IDLE, POST_SHOOT, or other — show zone status
                    state = inShuttleZone ? LEDState.SHUTTLE_ZONE : LEDState.IDLE;
                }
            }
        }

        // Override: forced shuttle mode indicator
        if (robotState.getShuttleOverride() == RobotState.ShuttleOverride.FORCE_SHUTTLE
                && edu.wpi.first.wpilibj.RobotState.isEnabled()) {
            // Only override non-shooting states to show shuttle mode
            if (state != LEDState.SHUTTLE_SHOOTING && state != LEDState.ALLIANCE_SHOOTING
                    && state != LEDState.SPINNING_UP) {
                state = LEDState.SHUTTLE_MODE;
            }
        }

        leds.setState(state);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
