package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Intake.Intake;

public class AutoIntakeSequence extends InstantCommand {

    public AutoIntakeSequence(Intake intake) {
        super(() -> {
            intake.extendFull();
            intake.intakeFuel();
        }, intake);
    }
}