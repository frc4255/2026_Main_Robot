package frc.robot.commands.Safety;

import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.RobotState;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Spindexer.Spindexer;

/**
 * Monitors bus voltage and derates shooter/feed if brownout risk is detected.
 * Sets the lowBattery flag in RobotState; UpdateLEDState reads it with the highest priority.
 */
public class MonitorBrownout extends Command {
    private final Flywheel flywheel;
    private final Spindexer spindexer;
    private final RobotState robotState;

    public MonitorBrownout(Flywheel flywheel, Spindexer spindexer, RobotState robotState) {
        this.flywheel = flywheel;
        this.spindexer = spindexer;
        this.robotState = robotState;
        // Do not claim subsystem requirements — this command reads voltage and sets a flag.
        // The Supervisor owns the flywheel/spindexer; derate calls here are advisory only.
    }

    @Override
    public void execute() {
        double voltage = RobotController.getBatteryVoltage();

        if (voltage <= Constants.Power.BROWNOUT_CRITICAL_VOLTS) {
            robotState.setLowBattery(true);
            spindexer.stopSpindexer();
            flywheel.stop();
            return;
        }

        if (voltage <= Constants.Power.BROWNOUT_WARNING_VOLTS) {
            robotState.setLowBattery(true);
            flywheel.start();
            flywheel.speedRequest(robotState.getShooterRPM() * 0.7);
        } else {
            robotState.setLowBattery(false);
        }
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

