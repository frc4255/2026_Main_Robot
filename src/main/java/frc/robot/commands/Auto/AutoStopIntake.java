package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.subsystems.Intake.Intake;

public class AutoStopIntake extends InstantCommand {

    public AutoStopIntake(Intake intake) {
        super(() -> intake.stopRoller(), intake);
    }
}