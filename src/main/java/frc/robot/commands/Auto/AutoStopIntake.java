package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Spindexer.Spindexer;

public class AutoStopIntake extends InstantCommand {

    public AutoStopIntake(Intake intake, Spindexer spindexer) {
        super(() -> {
            intake.stopRoller();
            spindexer.stopSpindexer();
        }, intake, spindexer);
    }
}