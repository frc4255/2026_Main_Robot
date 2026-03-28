package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Supervisor;

public class AutoStopIntake extends InstantCommand {

    public AutoStopIntake(Supervisor supervisor) {
        super(() -> supervisor.setMode(Supervisor.Mode.IDLE), supervisor);
    }
}