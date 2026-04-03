package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Supervisor;
import frc.robot.subsystems.Intake.Intake;

public class AutoIntakeSequence extends SequentialCommandGroup {

    public AutoIntakeSequence(Supervisor supervisor, Intake intake) {
        addCommands(
            new InstantCommand(() -> {
                intake.extendFull();
                intake.intakeFuel();
                supervisor.setMode(Supervisor.Mode.INTAKING);
            }, supervisor, intake)
        );
    }
}
