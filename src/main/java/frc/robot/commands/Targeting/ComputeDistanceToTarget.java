package frc.robot.commands.Targeting;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

/** Computes and logs distance to active target. */
public class ComputeDistanceToTarget extends InstantCommand {
    public ComputeDistanceToTarget(RobotState robotState) {
        super(() -> Logger.recordOutput("Targeting/DistanceMeters", robotState.getDistanceToTarget()));
    }
}
