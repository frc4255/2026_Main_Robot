package frc.robot.commands.Targeting;

import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.RobotState;
import org.littletonrobotics.junction.Logger;

/** Logs interpolated shooter RPM from shot model. */
public class GetInterpolatedShooterRPM extends InstantCommand {
    public GetInterpolatedShooterRPM(RobotState robotState) {
        super(() -> Logger.recordOutput("Targeting/FlywheelRPM", robotState.getShooterRPM()));
    }
}
