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

public class Path4Red extends SequentialCommandGroup {

    public Path4Red(Swerve drive, Flywheel flywheel, VariableHood hood,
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
            new InstantCommand(() -> p4.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.followRed(p4, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p4b, drive),
                AutoBuilder.intake(intake)
            ),
            AutoBuilder.stopIntake(intake),

            AutoBuilder.followRed(p4c, drive),
            AutoBuilder.followRed(p4d, drive),
            AutoBuilder.shoot(flywheel, hood, spindexer, robotState, drive),

            AutoBuilder.followRed(p4e, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p4f, drive),
                AutoBuilder.intake(intake)
            ),
            AutoBuilder.stopIntake(intake),

            AutoBuilder.followRed(p4g, drive),
            AutoBuilder.shoot(flywheel, hood, spindexer, robotState, drive)
        );
    }
}