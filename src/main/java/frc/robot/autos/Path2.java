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

public class Path2 extends SequentialCommandGroup {

    public Path2(Swerve drive, Flywheel flywheel, Spindexer spindexer,
                 Intake intake, VariableHood hood, Turret turret, RobotState robotState) {

        var p2  = Choreo.<SwerveSample>loadTrajectory("P2").get();
        var p2b = Choreo.<SwerveSample>loadTrajectory("P2b").get();
        var p2c = Choreo.<SwerveSample>loadTrajectory("P2c").get();
        var p2d = Choreo.<SwerveSample>loadTrajectory("P2d").get();

        addCommands(
            new InstantCommand(() -> p2.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            // Cycle 1
            AutoBuilder.follow(p2, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p2b, drive),
                AutoBuilder.intake(intake, spindexer)
            ),
            AutoBuilder.stopIntake(intake, spindexer),

            AutoBuilder.follow(p2c, drive),

            new ParallelRaceGroup(
                AutoBuilder.follow(p2d, drive),
                AutoBuilder.shoot(flywheel, spindexer, hood, turret, robotState)
            ),

            // Cycle 2
            new InstantCommand(() -> p2.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.follow(p2, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p2b, drive),
                AutoBuilder.intake(intake, spindexer)
            ),
            AutoBuilder.stopIntake(intake, spindexer),

            AutoBuilder.follow(p2c, drive),

            new ParallelRaceGroup(
                AutoBuilder.follow(p2d, drive),
                AutoBuilder.shoot(flywheel, spindexer, hood, turret, robotState)
            )
        );
    }
}
