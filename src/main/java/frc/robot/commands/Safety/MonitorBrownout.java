package frc.robot.commands.Safety;

import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.LEDs.LEDs;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Spindexer.Spindexer;

/**
 * Monitors bus voltage and derates shooter/feed if brownout risk is detected.
 */
public class MonitorBrownout extends Command {
    private final Flywheel flywheel;
    private final Spindexer spindexer;
    private final LEDs leds;
    private final RobotState robotState;

    public MonitorBrownout(Flywheel flywheel, Spindexer spindexer, LEDs leds, RobotState robotState) {
        this.flywheel = flywheel;
        this.spindexer = spindexer;
        this.leds = leds;
        this.robotState = robotState;
        // Deliberately do not claim requirements to allow cooperative safety overlay.
    }

    @Override
    public void execute() {
        double voltage = RobotController.getBatteryVoltage();

        if (voltage <= Constants.Power.BROWNOUT_CRITICAL_VOLTS) {
            spindexer.stopSpindexer();
            leds.setState(LEDState.LOW_BATTERY);
            flywheel.stop();
            return;
        }

        if (voltage <= Constants.Power.BROWNOUT_WARNING_VOLTS) {
            leds.setState(LEDState.LOW_BATTERY);
            flywheel.start();
            flywheel.speedRequest(robotState.getShooterRPM() * 0.7);
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

