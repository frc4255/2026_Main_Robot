package frc.robot.commands.Targeting;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

/** Reports whether the robot is in scoring range. */
public class IsInScoringRange extends InstantCommand {
    public IsInScoringRange(RobotState robotState) {
        super(() -> Logger.recordOutput("Targeting/InScoringRange", robotState.isInScoringRange()));
    }
}
