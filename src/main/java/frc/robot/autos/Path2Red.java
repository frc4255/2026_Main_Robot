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

public class Path2Red extends SequentialCommandGroup {

    public Path2Red(Swerve drive, Flywheel flywheel, VariableHood hood,
                    Spindexer spindexer, Intake intake, RobotState robotState) {

        var p2  = Choreo.<SwerveSample>loadTrajectory("P2").get();
        var p2b = Choreo.<SwerveSample>loadTrajectory("P2b").get();
        var p2c = Choreo.<SwerveSample>loadTrajectory("P2c").get();
        var p2d = Choreo.<SwerveSample>loadTrajectory("P2d").get();

        addCommands(
            new InstantCommand(() -> drive.setVisionEnabled(false)),
            new WaitCommand(0.1),
            new InstantCommand(() -> p2.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            // Cycle 1
            AutoBuilder.followRed(p2, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p2b, drive),
                AutoBuilder.intake(intake)
            ),
            AutoBuilder.stopIntake(intake),

            AutoBuilder.followRed(p2c, drive),
            AutoBuilder.followRed(p2d, drive),
            AutoBuilder.shoot(flywheel, hood, spindexer, robotState, drive),

            // Cycle 2
            new InstantCommand(() -> drive.resetAutoControllers()),
            new InstantCommand(() -> p2.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.followRed(p2, drive),

            new ParallelRaceGroup(
                AutoBuilder.followRed(p2b, drive),
                AutoBuilder.intake(intake)
            ),
            AutoBuilder.stopIntake(intake),

            AutoBuilder.followRed(p2c, drive),
            AutoBuilder.followRed(p2d, drive),
            AutoBuilder.shoot(flywheel, hood, spindexer, robotState, drive)
        );
    }
}