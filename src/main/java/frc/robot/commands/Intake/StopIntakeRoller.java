package frc.robot.commands.Intake;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Intake.Intake;

/** Stops the intake roller. */
public class StopIntakeRoller extends InstantCommand {
    public StopIntakeRoller(Intake intake) {
        super(intake::stopRoller, intake);
    }
}
