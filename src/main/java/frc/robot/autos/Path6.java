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

public class Path6 extends SequentialCommandGroup {

    public Path6(Swerve drive, Flywheel flywheel, Spindexer spindexer,
                 Intake intake, VariableHood hood, Turret turret, RobotState robotState) {

        var p6  = Choreo.<SwerveSample>loadTrajectory("P6").get();
        var p6b = Choreo.<SwerveSample>loadTrajectory("P6b").get();
        var p6c = Choreo.<SwerveSample>loadTrajectory("P6c").get();

        addCommands(
            new InstantCommand(() -> p6.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.shoot(flywheel, spindexer, hood, turret, robotState),

            AutoBuilder.follow(p6, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p6b, drive),
                AutoBuilder.intake(intake, spindexer)
            ),
            AutoBuilder.stopIntake(intake, spindexer),

            AutoBuilder.follow(p6c, drive),

            AutoBuilder.shoot(flywheel, spindexer, hood, turret, robotState)
        );
    }
}
