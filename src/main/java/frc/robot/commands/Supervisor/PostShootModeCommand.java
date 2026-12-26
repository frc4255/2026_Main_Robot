package frc.robot.commands.Supervisor;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.LEDs.LEDs;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

/**
 * Supervisor-mode command for POST_SHOOT: coast down flywheel, zero and stow hood, keep intake
 * extended, move spindexer to safe position.
 */
public class PostShootModeCommand extends Command {
    private final Intake intake;
    private final Spindexer spindexer;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final LEDs leds;

    public PostShootModeCommand(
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

        addRequirements(intake, spindexer, hood, flywheel, leds);
    }

    @Override
    public void initialize() {
        flywheel.coastDown();
    }

    @Override
    public void execute() {
        hood.zeroAndStow();
        intake.extendFull();
        spindexer.goToIndexedPosition();
    }

    @Override
    public boolean isFinished() {
        return hood.isZeroed();
    }
}

