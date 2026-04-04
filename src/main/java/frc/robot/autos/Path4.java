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

public class Path4 extends SequentialCommandGroup {

    public Path4(Swerve drive, Flywheel flywheel, VariableHood hood,
                 Spindexer spindexer, Intake intake, RobotState robotState) {

        var p4  = Choreo.<SwerveSample>loadTrajectory("P4").get();
        var p4b = Choreo.<SwerveSample>loadTrajectory("P4b").get();
        var p4c = Choreo.<SwerveSample>loadTrajectory("P4c").get();
        var p4d = Choreo.<SwerveSample>loadTrajectory("P4d").get();
        var p4e = Choreo.<SwerveSample>loadTrajectory("P4e").get();
        var p4f = Choreo.<SwerveSample>loadTrajectory("P4f").get();
        var p4g = Choreo.<SwerveSample>loadTrajectory("P4g").get();

        addCommands(
            new InstantCommand(() -> drive.setVisionEnabled(false)),
            new WaitCommand(0.1),
            new InstantCommand(() -> p4.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.follow(p4, drive),

            new ParallelRaceGroup(
                AutoBuilder.follow(p4b, drive),
                AutoBuilder.intake(intake)
            ),
            AutoBuilder.stopIntake(intake),

            AutoBuilder.follow(p4c, drive),
            AutoBuilder.follow(p4d, drive),
            AutoBuilder.shoot(flywheel, hood, spindexer, robotState, drive),

            AutoBuilder.follow(p4e, drive),

            new ParallelRaceGroup(
                AutoBuilder.follow(p4f, drive),
                AutoBuilder.intake(intake)
            ),
            AutoBuilder.stopIntake(intake),

            AutoBuilder.follow(p4g, drive),
            AutoBuilder.shoot(flywheel, hood, spindexer, robotState, drive)
        );
    }
}