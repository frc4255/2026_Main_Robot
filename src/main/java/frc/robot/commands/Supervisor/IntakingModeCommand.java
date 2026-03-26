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
 * Supervisor-mode command for INTAKING: runs intake only, keeps spindexer stopped, pre-spins
 * flywheel, hood stowed, and leaves turret to background auto-aim.
 */
public class IntakingModeCommand extends Command {
    private final Intake intake;
    private final Spindexer spindexer;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final LEDs leds;
    private final RobotState robotState;

    public IntakingModeCommand(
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
    public void initialize() {
        flywheel.start();
    }

    @Override
    public void execute() {
        intake.extendFull();
        intake.intakeFuel();
        spindexer.stopSpindexer();
        hood.goToStowed();

        flywheel.speedRequest(robotState.getShooterRPM());
        leds.setState(LEDState.INTAKING);
    }

    @Override
    public void end(boolean interrupted) {
        intake.stopRoller();
        spindexer.stopSpindexer();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

