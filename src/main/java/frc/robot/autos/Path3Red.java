package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;
import frc.robot.RobotState;

public class Path3Red extends SequentialCommandGroup {

    public Path3Red(Swerve drive, Flywheel flywheel, VariableHood hood,
                    Spindexer spindexer, Intake intake, RobotState robotState) {

        var p3  = Choreo.<SwerveSample>loadTrajectory("P3").get();
        var p3b = Choreo.<SwerveSample>loadTrajectory("P3b").get();
        var p3c = Choreo.<SwerveSample>loadTrajectory("P3c").get();

        addCommands(
            new InstantCommand(() -> drive.setVisionEnabled(false)),
            new WaitCommand(0.1),
            new InstantCommand(() -> p3.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.shoot(flywheel, hood, spindexer, robotState, drive),
            AutoBuilder.followRed(p3, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p3b, drive),
                AutoBuilder.intake(intake)
            ),
            AutoBuilder.stopIntake(intake),

            AutoBuilder.followRed(p3c, drive),
            AutoBuilder.shoot(flywheel, hood, spindexer, robotState, drive)
        );
    }
}