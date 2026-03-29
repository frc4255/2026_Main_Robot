package frc.robot.commands.Auto;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc.robot.Supervisor;
import frc.robot.Swerve.Swerve;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;

public class AutoBuilder {

    public static final double DEFAULT_SHOOT_TIME = 2.5;

    public static Command follow(Trajectory<SwerveSample> traj, Swerve drive) {
    Timer timer = new Timer();
    // Use array to allow mutation inside lambda
    boolean[] isRed = {false};
    return new FunctionalCommand(
        () -> {
            // Check alliance HERE, not at construction time
            isRed[0] = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
            timer.restart();
        },
        () -> traj.sampleAt(timer.get(), isRed[0]).ifPresent(drive::followTrajectory),
        interrupted -> drive.drive(
            new edu.wpi.first.math.geometry.Translation2d(0, 0), 0, true, false),
        () -> timer.get() >= traj.getTotalTime(),
        drive
    );
    }

    public static Command setInitialPose(Trajectory<SwerveSample> traj, Swerve drive) {
    return new InstantCommand(() -> {
        boolean isRed = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
        traj.getInitialPose(isRed).ifPresent(drive::setPose);
    });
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