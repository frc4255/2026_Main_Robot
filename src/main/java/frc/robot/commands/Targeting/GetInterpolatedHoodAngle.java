package frc.robot.commands.Targeting;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

/** Logs interpolated hood angle from shot model. */
public class GetInterpolatedHoodAngle extends InstantCommand {
    public GetInterpolatedHoodAngle(RobotState robotState) {
        super(() -> Logger.recordOutput("Targeting/HoodAngleDeg", robotState.getHoodAngleDeg()));
    }
}
