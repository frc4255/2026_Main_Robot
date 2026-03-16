package frc.robot.subsystems.Shooter.VariableHood;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.StateManager.RobotStateMachine;
import frc.robot.TestModeUtil;
import frc.robot.sim.SimConstants;
import frc.robot.subsystems.Shooter.ShooterConstants;
import org.littletonrobotics.junction.Logger;

/**
 * Variable hood subsystem modeled after the Flywheel structure: PID + feedforward control on hood
 * angle in radians, with sim/real IO abstraction.
 */
public class VariableHood extends SubsystemBase {
    private final VariableHoodIO io;
    private final VariableHoodInputsAutoLogged inputs = new VariableHoodInputsAutoLogged();

    // PID/FF use radians, so no unit conversion helpers needed
    private final PIDController pid;
    private final SimpleMotorFeedforward ff;

    private final Supplier<RobotStateMachine> stateMachineSupplier;
    private final Supplier<Pose2d> poseSupplier;

    private double angleRequestRad = 0.0;
    private boolean isZeroed = false;

    public VariableHood(Supplier<RobotStateMachine> stateMachineSupplier, Supplier<Pose2d> poseSupplier) {
        this(RobotBase.isReal() ? new VariableHoodIOReal() : new VariableHoodIOSim(),
                stateMachineSupplier, poseSupplier);
    }

    public VariableHood(VariableHoodIO io, Supplier<RobotStateMachine> stateMachineSupplier, Supplier<Pose2d> poseSupplier) {
        this.io = io;
        this.stateMachineSupplier = stateMachineSupplier;
        this.poseSupplier = poseSupplier;

        boolean isReal = RobotBase.isReal();
        double kP = isReal
                ? ShooterConstants.VariableHood.VARIABLE_HOOD_kP
                : SimConstants.Tuning.VariableHood.VARIABLE_HOOD_kP;
        double kD = isReal ? 0.0 : SimConstants.Tuning.VariableHood.VARIABLE_HOOD_kD;

        pid = new PIDController(kP, 0.0, kD);
        ff = new SimpleMotorFeedforward(
                isReal
                        ? ShooterConstants.VariableHood.VARIABLE_HOOD_FEEDFORWARD_kS
                        : SimConstants.Tuning.VariableHood.VARIABLE_HOOD_FEEDFORWARD_kS,
                isReal
                        ? ShooterConstants.VariableHood.VARIABLE_HOOD_FEEDFORWARD_kV
                        : SimConstants.Tuning.VariableHood.VARIABLE_HOOD_FEEDFORWARD_kV,
                isReal
                        ? ShooterConstants.VariableHood.VARIABLE_HOOD_FEEDFORWARD_kA
                        : SimConstants.Tuning.VariableHood.VARIABLE_HOOD_FEEDFORWARD_kA);

        pid.setTolerance(Math.toRadians(1.0)); // TODO: tune tolerance (radians)

        // Provide a simulation fallback so the hood follows commands in sim with untuned gains.
        if (RobotBase.isSimulation() && Math.abs(kP) < 1e-6 && Math.abs(kD) < 1e-6) {
            pid.setPID(4.0, 0.0, 0.2);
        }
    }

    public void setAngleDegrees(double angleDeg) {
        angleRequestRad = Math.toRadians(angleDeg);
    }

    public void setAngleRadians(double angleRad) {
        angleRequestRad = angleRad;
    }

    public void goToStowed() {
        setAngleRadians(0.0);
    }

    public void zeroAndStow() {
        isZeroed = true;
        goToStowed();
    }

    public boolean isZeroed() {
        return isZeroed;
    }

    public boolean atSetpoint() {
        return pid.atSetpoint();
    }

    public double getAngleRadians() {
        return inputs.positionRad;
    }

    public void stop() {
        io.stop();
    }

    private void updateInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("VariableHood", inputs);
    }

    private void controlToSetpoint(double targetRad) {
        double current = inputs.positionRad;
        double pidVolts = pid.calculate(current, targetRad);
        // Desired velocity is zero (hold angle). If you add motion profiling,
        // pass desired velocity/accel into feedforward instead.
        double ffVolts = ff.calculate(0.0);
        double volts = pidVolts + ffVolts;
        io.setVoltage(MathUtil.clamp(volts, -12.0, 12.0));
    }

    @Override
    public void periodic() {
        updateInputs();

        if (TestModeUtil.isRealTest()) {
            stop();
            return;
        }

        // Placeholder: choose behavior by state machine if needed later
        switch (stateMachineSupplier.get()) {
            default:
                controlToSetpoint(angleRequestRad);
                break;
        }

        if (Math.abs(inputs.positionRad) < Math.toRadians(1.0)) {
            isZeroed = true;
        }
    }
}
