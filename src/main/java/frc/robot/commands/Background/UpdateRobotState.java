package frc.robot.commands.Background;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.Swerve.Swerve;

/** Continuous background command to push drive pose/velocity into RobotState. */
public class UpdateRobotState extends Command {
    private final RobotState robotState;
    private final Swerve swerve;

    public UpdateRobotState(RobotState robotState, Swerve swerve) {
        this.robotState = robotState;
        this.swerve = swerve;
    }

    @Override
    public void execute() {
        robotState.updateFromDrive(swerve.getPose(), swerve.getFieldRelativeChassisSpeeds());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

