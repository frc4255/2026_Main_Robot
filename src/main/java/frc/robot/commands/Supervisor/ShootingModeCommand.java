package frc.robot.commands.Supervisor;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotState;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.LEDs.LEDState;
import frc.robot.subsystems.LEDs.LEDs;
import frc.robot.subsystems.Shooter.Flywheel.Flywheel;
import frc.robot.subsystems.Shooter.VariableHood.VariableHood;
import frc.robot.subsystems.Spindexer.Spindexer;

/**
 * Supervisor-mode command for SHOOTING: flywheel full RPM, hood interpolated, turret auto-aim
 * running separately, continuous feed/agitate.
 */
public class ShootingModeCommand extends Command {
    private final Intake intake;
    private final Spindexer spindexer;
    private final VariableHood hood;
    private final Flywheel flywheel;
    private final LEDs leds;
    private final RobotState robotState;

    public ShootingModeCommand(
            Intake intake,
            Spindexer spindexer,
            VariableHood hood,
            Flywheel flywheel,
            LEDs leds,
            RobotState robotState) {
        this.intake = intake;
        this.spindexer = spindexer;
        this.hood = hood;
        this.flywheel = flywheel;
        this.leds = leds;
        this.robotState = robotState;
        addRequirements(intake, spindexer, hood, flywheel, leds);
    }

    @Override
    public void initialize() {
        flywheel.shoot();
        leds.setState(LEDState.SPINNING_UP);
    }

    @Override
    public void execute() {
        flywheel.speedRequest(robotState.getShooterRPM());
        hood.setAngleDegrees(robotState.getHoodAngleDeg());
        spindexer.runSpindexer();
        intake.agitate();

        if (flywheel.isReady()) {
            leds.setState(LEDState.READY_TO_SHOOT);
        } else {
            leds.setState(LEDState.SPINNING_UP);
        }
    }

    @Override
    public void end(boolean interrupted) {
        intake.stopRoller();
        spindexer.stopSpindexer();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}

