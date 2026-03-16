package frc.robot.commands.Intake;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Intake.Intake;

/** Profiled move to max extension. */
public class ExtendIntakeFull extends InstantCommand {
    public ExtendIntakeFull(Intake intake) {
        super(intake::extendFull, intake);
    }
}
