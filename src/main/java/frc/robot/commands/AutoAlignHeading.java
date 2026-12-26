package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.Swerve.Swerve;

/**
 * Locks heading to a target while driving field-relative.
 */
public class AutoAlignHeading extends Command {
    private final Swerve swerve;
    private final DoubleSupplier xSupplier;
    private final DoubleSupplier ySupplier;
    private final DoubleSupplier targetHeadingRadSupplier;
    private final PIDController headingController = new PIDController(4.0, 0.0, 0.2);

    public AutoAlignHeading(
            Swerve swerve,
            DoubleSupplier xSupplier,
            DoubleSupplier ySupplier,
            DoubleSupplier targetHeadingRadSupplier) {
        this.swerve = swerve;
        this.xSupplier = xSupplier;
        this.ySupplier = ySupplier;
        this.targetHeadingRadSupplier = targetHeadingRadSupplier;
        headingController.enableContinuousInput(-Math.PI, Math.PI);
        addRequirements(swerve);
    }

    @Override
    public void execute() {
        double rotation =
                headingController.calculate(swerve.getHeading().getRadians(), targetHeadingRadSupplier.getAsDouble());
        swerve.drive(
                new Translation2d(xSupplier.getAsDouble(), ySupplier.getAsDouble()).times(Constants.Swerve.maxSpeed),
                rotation,
                true,
                true);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

