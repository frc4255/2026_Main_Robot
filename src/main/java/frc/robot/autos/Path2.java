package frc.robot.autos;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import edu.wpi.first.wpilibj2.command.*;
import frc.robot.Swerve.Swerve;
import frc.robot.commands.Auto.*;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Intake.*;
import frc.robot.Supervisor;

public class Path2 extends SequentialCommandGroup {

    public Path2(Swerve drive, Supervisor supervisor, Flywheel flywheel, Intake intake) {

        var p2  = Choreo.<SwerveSample>loadTrajectory("P2").get();
        var p2b = Choreo.<SwerveSample>loadTrajectory("P2b").get();
        var p2c = Choreo.<SwerveSample>loadTrajectory("P2c").get();
        var p2d = Choreo.<SwerveSample>loadTrajectory("P2d").get();

        addCommands(
            new InstantCommand(() -> supervisor.setMode(Supervisor.Mode.DONOTHING), supervisor),
            new WaitCommand(0.1),
            new InstantCommand(() -> p2.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.5),

            // Cycle 1
            AutoBuilder.follow(p2, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p2b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.follow(p2c, drive),

            
            AutoBuilder.follow(p2d, drive),
            AutoBuilder.shoot(supervisor, flywheel, drive),
            

            // Cycle 2
            new InstantCommand(() -> drive.resetAutoControllers()),
            new InstantCommand(() -> p2.getInitialPose(false).ifPresent(drive::setPose)),
            new WaitCommand(0.1),

            AutoBuilder.follow(p2, drive),

            new ParallelDeadlineGroup(
                AutoBuilder.follow(p2b, drive),
                AutoBuilder.intake(supervisor, intake)
            ),
            AutoBuilder.stopIntake(supervisor, intake),

            AutoBuilder.follow(p2c, drive),

           
            AutoBuilder.follow(p2d, drive),
            AutoBuilder.shoot(supervisor, flywheel, drive)
            
        );
    }
}
