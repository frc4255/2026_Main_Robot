package frc.robot.autos;

import java.io.IOException;
import java.util.Optional;

import choreo.Choreo;
import choreo.auto.AutoFactory;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.RobotContainer;

public class auto1 extends SequentialCommandGroup{
    public auto1(Swerve s_Swerve) {        
        Optional<Trajectory<SwerveSample>> optionalTrajectory = Choreo.loadTrajectory("test");
        Trajectory<SwerveSample> myTrajectory = optionalTrajectory.get();


        addCommands(
            new InstantCommand(() -> s_Swerve.setPose(optionalTrajectory.get().getInitialPose(DriverStation.getAlliance().orElse(Alliance.Blue).equals(Alliance.Red)).get())),
            new WaitCommand(0.1),
            new SwerveFollower(s_Swerve, myTrajectory),
            new ParallelCommandGroup(
                //s_Swerve.followPathCommand(path0),
                new SequentialCommandGroup(
                    new WaitCommand(2.4), //TODO TUNE THIS
                    new L1Assist(manager, s_Pivot, s_Elevator, s_WristPitch, s_WristRoll).withTimeout(3),
                    new ExtakeCoral(s_EndEffector).withTimeout(0.5), //TODO TUNE THIS
                    new Stow(manager, s_Pivot, s_Elevator, s_WristPitch, s_WristRoll)                    
                )
            )


        );




    }
}