package frc.robot.commands.Supervisor;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.LEDs.LEDs;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

/**
 * Supervisor-mode command that holds the robot in IDLE: intake extended, rollers stopped, flywheel
 * idling if in range, and turret handled by background auto-aim.
 */
public class IdleModeCommand extends Command {
    private final Intake intake;
    private final Spindexer spindexer;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final LEDs leds;
    private final RobotState robotState;

    public IdleModeCommand(
            Intake intake,
            Spindexer spindexer,
            VariableHood hood,
            Flywheel flywheel,
            LEDs leds,
            RobotState robotState) {
        this.intake = intake;
        this.spindexer = spindexer;
        this.hood = hood;
        this.flywheel = flywheel;
        this.leds = leds;
        this.robotState = robotState;

        addRequirements(intake, spindexer, hood, flywheel, leds);
    }

    @Override
    public void execute() {
        intake.extendFull();
        intake.stopRoller();
        spindexer.stopSpindexer();
        hood.goToStowed();

        if (robotState.isInScoringRange()) {
            flywheel.start();
            flywheel.speedRequest(robotState.getShooterRPM() * 0.5);
        } else {
            flywheel.stop();
        }

        leds.setState(LEDState.IDLE);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

