package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Supervisor;
import frc.robot.subsystems.Intake.Intake;

public class AutoStopIntake extends InstantCommand {

    public AutoStopIntake(Supervisor supervisor, Intake intake) {
        super(() -> {
            intake.stopRoller();
            supervisor.setMode(Supervisor.Mode.IDLE);
        }, supervisor, intake);
    }
}
