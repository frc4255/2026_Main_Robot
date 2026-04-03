package frc.robot.commands.Auto;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

public class AutoBuilder {

    public static final double DEFAULT_SHOOT_TIME = 2.5;

    //Blue alliance
    public static Command follow(Trajectory<SwerveSample> traj, Swerve drive) {
        Timer timer = new Timer();
        return new FunctionalCommand(
            () -> timer.restart(),
            () -> traj.sampleAt(timer.get(), false).ifPresent(drive::followTrajectory),
            interrupted -> drive.drive(
                new edu.wpi.first.math.geometry.Translation2d(0, 0), 0, true, false),
            () -> timer.get() >= traj.getTotalTime(),
            drive
        );
    }


    //Red alliance
    public static Command followRed(Trajectory<SwerveSample> traj, Swerve drive) {
        Timer timer = new Timer();
        return new FunctionalCommand(
            () -> timer.restart(),
            () -> traj.sampleAt(timer.get(), true).ifPresent(drive::followTrajectory),
            interrupted -> drive.drive(
                new edu.wpi.first.math.geometry.Translation2d(0, 0), 0, true, false),
            () -> timer.get() >= traj.getTotalTime(),
            drive
        );
    }
    
    public static Command shoot(Supervisor supervisor, Flywheel flywheel) {
        return new AutoShootSequence(supervisor, flywheel, DEFAULT_SHOOT_TIME);
    }

    public static Command shoot(Supervisor supervisor, Flywheel flywheel, double seconds) {
        return new AutoShootSequence(supervisor, flywheel, seconds);
    }

    public static Command intake(Supervisor supervisor) {
        return new AutoIntakeSequence(supervisor);
    }

    public static Command stopIntake(Supervisor supervisor) {
        return new AutoStopIntake(supervisor);
    }
}