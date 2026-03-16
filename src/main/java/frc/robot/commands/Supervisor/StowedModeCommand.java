package frc.robot.commands.Supervisor;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.LEDs.LEDs;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

/** Supervisor-mode command for STOWED: retract intake, index spindexer, hood stowed. */
public class StowedModeCommand extends Command {
    private final Intake intake;
    private final Spindexer spindexer;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final LEDs leds;

    public StowedModeCommand(
            Intake intake,
            Spindexer spindexer,
            VariableHood hood,
            Flywheel flywheel,
            LEDs leds) {
        this.intake = intake;
        this.spindexer = spindexer;
        this.hood = hood;
        this.flywheel = flywheel;
        this.leds = leds;

        addRequirements(intake, spindexer, hood, leds);
        // Intentionally do not require flywheel to allow it to maintain previous state.
    }

    @Override
    public void initialize() {
        leds.setState(LEDState.STOWED);
    }

    @Override
    public void execute() {
        intake.stow();
        spindexer.goToIndexedPosition();
        hood.goToStowed();
        // Flywheel state intentionally unchanged.
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

