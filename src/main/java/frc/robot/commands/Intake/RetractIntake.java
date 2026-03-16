package frc.robot.commands.Intake;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Intake.Intake;

/** Profiled move to retracted position. */
public class RetractIntake extends InstantCommand {
    public RetractIntake(Intake intake) {
        super(intake::retract, intake);
    }
}
