package frc.robot.commands.Auto;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Supervisor;

public class AutoIntakeSequence extends InstantCommand {
    public AutoIntakeSequence(Supervisor supervisor) {
        super(() -> supervisor.setMode(Supervisor.Mode.INTAKING), supervisor);
    }
}
