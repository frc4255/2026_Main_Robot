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

public class Path3 extends SequentialCommandGroup {

    public Path3(Swerve drive, Flywheel flywheel, Spindexer spindexer,
                 Intake intake, VariableHood hood, Turret turret, RobotState robotState) {

        var p3  = Choreo.<SwerveSample>loadTrajectory("P3").get();
        var p3b = Choreo.<SwerveSample>loadTrajectory("P3b").get();
        var p3c = Choreo.<SwerveSample>loadTrajectory("P3c").get();

        addCommands(
            new InstantCommand(() -> p3.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.shoot(flywheel, spindexer, hood, turret, robotState),

            AutoBuilder.follow(p3, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p3b, drive),
                AutoBuilder.intake(intake, spindexer)
            ),
            AutoBuilder.stopIntake(intake, spindexer),

            AutoBuilder.follow(p3c, drive),

            AutoBuilder.shoot(flywheel, spindexer, hood, turret, robotState)
        );
    }
}
