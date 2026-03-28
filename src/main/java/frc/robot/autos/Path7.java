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

public class Path7 extends SequentialCommandGroup {

    public Path7(Swerve drive, Flywheel flywheel, Spindexer spindexer,
                 Intake intake, VariableHood hood, Turret turret, RobotState robotState) {

        var p7  = Choreo.<SwerveSample>loadTrajectory("P7").get();
        var p7b = Choreo.<SwerveSample>loadTrajectory("P7b").get();
        var p7c = Choreo.<SwerveSample>loadTrajectory("P7c").get();

        addCommands(
            new InstantCommand(() -> p7.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            // Cycle 1
            AutoBuilder.follow(p7, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p7b, drive),
                AutoBuilder.intake(intake, spindexer)
            ),
            AutoBuilder.stopIntake(intake, spindexer),

            AutoBuilder.follow(p7c, drive),
            AutoBuilder.shoot(flywheel, spindexer, hood, turret, robotState),

            // Cycle 2
            new InstantCommand(() -> p7.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.follow(p7, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p7b, drive),
                AutoBuilder.intake(intake, spindexer)
            ),
            AutoBuilder.stopIntake(intake, spindexer),

            AutoBuilder.follow(p7c, drive),
            AutoBuilder.shoot(flywheel, spindexer, hood, turret, robotState)
        );
    }
}
