package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.RobotState;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.Turret.Turret;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

public class Path4 extends SequentialCommandGroup {

    public Path4(Swerve drive, Flywheel flywheel, Spindexer spindexer,
                 Intake intake, VariableHood hood, Turret turret, RobotState robotState) {

        var p4  = Choreo.<SwerveSample>loadTrajectory("P4").get();
        var p4b = Choreo.<SwerveSample>loadTrajectory("P4b").get();
        var p4c = Choreo.<SwerveSample>loadTrajectory("P4c").get();
        var p4d = Choreo.<SwerveSample>loadTrajectory("P4d").get();
        var p4e = Choreo.<SwerveSample>loadTrajectory("P4e").get();
        var p4f = Choreo.<SwerveSample>loadTrajectory("P4f").get();
        var p4g = Choreo.<SwerveSample>loadTrajectory("P4g").get();

        addCommands(
            new InstantCommand(() -> p4.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.follow(p4, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p4b, drive),
                AutoBuilder.intake(intake, spindexer)
            ),
            AutoBuilder.stopIntake(intake, spindexer),

            AutoBuilder.follow(p4c, drive),

            new ParallelRaceGroup(
                AutoBuilder.follow(p4d, drive),
                AutoBuilder.shoot(flywheel, spindexer, hood, turret, robotState)
            ),

            AutoBuilder.follow(p4e, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p4f, drive),
                AutoBuilder.intake(intake, spindexer)
            ),
            AutoBuilder.stopIntake(intake, spindexer),

            AutoBuilder.follow(p4g, drive),

            AutoBuilder.shoot(flywheel, spindexer, hood, turret, robotState)
        );
    }
}
