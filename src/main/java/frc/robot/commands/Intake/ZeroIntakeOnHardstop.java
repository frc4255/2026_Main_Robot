package frc.robot.commands.Intake;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Intake.Intake;

/**
 * Drives the intake into its hardstop, watches for a current spike, then zeros the extension and
 * stows.
 */
public class ZeroIntakeOnHardstop extends Command {
    private final Intake intake;
    private double startTime;
    private boolean zeroed = false;

    public ZeroIntakeOnHardstop(Intake intake) {
        this.intake = intake;
        addRequirements(intake);
    }

    @Override
    public void initialize() {
        startTime = Timer.getFPGATimestamp();
        zeroed = false;
        intake.stow();
    }

    @Override
    public void execute() {
        intake.stow();
        if (!zeroed && intake.getExtensionCurrent() >= Constants.Intake.HARDSTOP_ZERO_CURRENT_THRESHOLD) {
            intake.zeroExtensionPosition();
            zeroed = true;
        }
    }

    @Override
    public boolean isFinished() {
        double elapsed = Timer.getFPGATimestamp() - startTime;
        return zeroed || elapsed >= Constants.Intake.HARDSTOP_ZERO_TIMEOUT_SEC;
    }

    @Override
    public void end(boolean interrupted) {
        intake.stopExtension();
        if (!zeroed && !interrupted) {
            DriverStation.reportWarning(
                    "Intake hardstop zero timed out before the current threshold was reached; position was not reset.",
                    false);
        }
    }
}

