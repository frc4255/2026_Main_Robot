package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Intake.*;

public class Path7Red extends SequentialCommandGroup {

    public Path7Red(Swerve drive, Supervisor supervisor, Flywheel flywheel, Intake intake) {

        var p7  = Choreo.<SwerveSample>loadTrajectory("P7").get();
        var p7b = Choreo.<SwerveSample>loadTrajectory("P7b").get();
        var p7c = Choreo.<SwerveSample>loadTrajectory("P7c").get();

        addCommands(
            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.DONOTHING), supervisor),
            new WaitCommand(0.1),
            new InstantCommand(() -> p7.getInitialPose(true).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            AutoBuilder.followRed(p7, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.followRed(p7b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.followRed(p7c, drive),
            AutoBuilder.shoot(supervisor, flywheel, drive),

            new InstantCommand(() -> drive.resetAutoControllers()),
            new InstantCommand(() -> p7.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.followRed(p7, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.followRed(p7b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.followRed(p7c, drive),
            AutoBuilder.shoot(supervisor, flywheel, drive)
        );
    }
}
