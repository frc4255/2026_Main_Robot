package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.StartEndCommand;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Spindexer.Spindexer;

// Runs intake and spindexer until interrupted by the enclosing auto group.
public class AutoIntakeSequence extends StartEndCommand {

    public AutoIntakeSequence(Intake intake, Spindexer spindexer) {
        super(
                () -> {
                    intake.extendFull();
                    intake.intakeFuel();
                    spindexer.runSpindexer();
                },
                () -> {
                    intake.stopRoller();
                    spindexer.stopSpindexer();
                },
                intake,
                spindexer);
    }
}
