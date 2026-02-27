package frc.robot.subsystems.Spindexer;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

public class Spindexer extends SubsystemBase {
    private final SpindexerIO io;
    private final SpindexerIOInputsAutoLogged inputs = new SpindexerIOInputsAutoLogged();

    private final ProfiledPIDController spindexerVelocityPID;
    private double spindexerVelocityGoal;

    public Spindexer() {
        this(RobotBase.isReal() ? new SpindexerIOReal() : new SpindexerIOSim());
    }

    public Spindexer(SpindexerIO io) {
        this.io = io;

        spindexerVelocityPID = new ProfiledPIDController(
                Constants.Spindexer.SPINDEXER_kP,
                Constants.Spindexer.SPINDEXER_kI,
                Constants.Spindexer.SPINDEXER_kD,
                new TrapezoidProfile.Constraints(
                        Constants.Spindexer.SPINDEXER_MAX_VELOCITY,
                        Constants.Spindexer.SPINDEXER_MAX_ACCELERATION));
        spindexerVelocityPID.setTolerance(Constants.Spindexer.SPINDEXER_VELOCITY_TOLERANCE);
        spindexerVelocityGoal = 0.0;
        spindexerVelocityPID.reset(0.0);
    }

    public void runRoller() {
        io.setRollerPercent(Constants.Spindexer.ROLLER_SPEED);
    }

    public void stopRoller() {
        io.stopRoller();
    }

    public void setSpindexerVelocity(double velocityRotPerSec) {
        spindexerVelocityGoal = velocityRotPerSec;
        spindexerVelocityPID.setGoal(velocityRotPerSec);
    }

    public void runSpindexer() {
        setSpindexerVelocity(Constants.Spindexer.SPINDEXER_VELOCITY);
        runRoller();
    }

    public void runSpindexerReverse() {
        setSpindexerVelocity(-Constants.Spindexer.SPINDEXER_VELOCITY);
        setRollerReverse();
    }

    public void stopSpindexer() {
        setSpindexerVelocity(0.0);
        stopRoller();
    }

    public void goToIndexedPosition() {
        setSpindexerVelocity(0.0);
    }

    public double getSpindexerPosition() {
        return inputs.spindexerPositionRot;
    }

    public boolean atIndexedPosition() {
        return Math.abs(getSpindexerPosition() - Constants.Spindexer.SPINDEXER_INDEX_POSITION_ROT)
                <= Constants.Spindexer.SPINDEXER_VELOCITY_TOLERANCE;
    }

    public boolean spindexerAtGoal() {
        return spindexerVelocityPID.atGoal();
    }

    public double getSpindexerVelocity() {
        return inputs.spindexerVelocityRotPerSec;
    }

    @Override
    public void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Spindexer", inputs);

        double pidOutput = spindexerVelocityPID.calculate(getSpindexerVelocity());
        double volts = MathUtil.clamp(pidOutput, -12.0, 12.0);
        io.setSpindexerVoltage(volts);

        Logger.recordOutput("Spindexer/SpindexerVelocity", getSpindexerVelocity());
        Logger.recordOutput("Spindexer/SpindexerVelocityGoal", spindexerVelocityGoal);
        Logger.recordOutput("Spindexer/SpindexerVoltage", volts);
        Logger.recordOutput("Spindexer/SpindexerPosition", inputs.spindexerPositionRot);
        Logger.recordOutput("Spindexer/RollerCurrent", inputs.rollerCurrentAmps);
        Logger.recordOutput("Spindexer/RotateCurrent", inputs.spindexerCurrentAmps);
    }

    private void setRollerReverse() {
        io.setRollerPercent(-Constants.Spindexer.ROLLER_SPEED);
    }
}
