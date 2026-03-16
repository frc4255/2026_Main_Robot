package frc.robot.commands.Targeting;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

/** Logs the currently selected active target (field zone + shuttle override). */
public class DetermineActiveTarget extends InstantCommand {
    public DetermineActiveTarget(RobotState robotState) {
        super(() -> Logger.recordOutput("Targeting/ActiveTarget", robotState.getActiveTarget()));
    }
}
