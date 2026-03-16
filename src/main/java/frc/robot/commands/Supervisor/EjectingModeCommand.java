package frc.robot.commands.Supervisor;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.LEDs.LEDs;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

/** Supervisor-mode command for EJECTING: outtake, reverse spindexer, flywheel stopped. */
public class EjectingModeCommand extends Command {
    private final Intake intake;
    private final Spindexer spindexer;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final LEDs leds;

    public EjectingModeCommand(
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
        leds.setState(LEDState.EJECTING);
        flywheel.stop();
        hood.goToStowed();
    }

    @Override
    public void execute() {
        intake.extendFull();
        intake.outtakeFuel();
        spindexer.runSpindexerReverse();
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

