package frc.robot.commands.Auto;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import frc.robot.RobotState;
import frc.robot.Swerve.Swerve;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

public class AutoBuilder {

    public static final double DEFAULT_SHOOT_TIME = 2.5;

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

    public static Command shoot(Flywheel flywheel, VariableHood hood,
                                Spindexer spindexer, RobotState robotState, Swerve drive) {
        return new AutoShootSequence(flywheel, hood, spindexer, robotState, drive, DEFAULT_SHOOT_TIME);
    }

    public static Command shoot(Flywheel flywheel, VariableHood hood,
                                Spindexer spindexer, RobotState robotState,
                                Swerve drive, double seconds) {
        return new AutoShootSequence(flywheel, hood, spindexer, robotState, drive, seconds);
    }

    public static Command intake(Intake intake) {
        return new AutoIntakeSequence(intake);
    }

    public static Command stopIntake(Intake intake) {
        return new AutoStopIntake(intake);
    }
}