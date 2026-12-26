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

public class Path7Red extends SequentialCommandGroup {

    public Path7Red(Swerve drive, Flywheel flywheel, VariableHood hood,
                    Spindexer spindexer, Intake intake, RobotState robotState) {

        var p7  = Choreo.<SwerveSample>loadTrajectory("P7").get();
        var p7b = Choreo.<SwerveSample>loadTrajectory("P7b").get();
        var p7c = Choreo.<SwerveSample>loadTrajectory("P7c").get();

        addCommands(
            new InstantCommand(() -> drive.setVisionEnabled(false)),
            new WaitCommand(0.1),
            new InstantCommand(() -> p7.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            // Cycle 1
            AutoBuilder.followRed(p7, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p7b, drive),
                AutoBuilder.intake(intake)
            ),
            AutoBuilder.stopIntake(intake),

            AutoBuilder.followRed(p7c, drive),
            AutoBuilder.shoot(flywheel, hood, spindexer, robotState, drive),

            // Cycle 2
            new InstantCommand(() -> drive.resetAutoControllers()),
            new InstantCommand(() -> p7.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.followRed(p7, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p7b, drive),
                AutoBuilder.intake(intake)
            ),
            AutoBuilder.stopIntake(intake),

            AutoBuilder.followRed(p7c, drive),
            AutoBuilder.shoot(flywheel, hood, spindexer, robotState, drive)
        );
    }
}