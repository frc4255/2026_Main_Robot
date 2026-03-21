package frc.robot.subsystems.Shooter.VariableHood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.TestModeUtil;
import frc.robot.sim.SimConstants;
import frc.robot.subsystems.Shooter.ShooterConstants;
import frc.robot.tuning.TuningManager;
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

    private double angleRequestRad = 0.0;
    private boolean isZeroed = false;

    public VariableHood() {
        this(RobotBase.isReal() ? new VariableHoodIOReal() : new VariableHoodIOSim());
    }

    public VariableHood(VariableHoodIO io) {
        this.io = io;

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

    /** Pull live PID gains from the dashboard and apply them. */
    private void updateGainsFromDashboard() {
        double newP = TuningManager.HOOD_kP.get();
        double newD = TuningManager.HOOD_kD.get();
        if (Math.abs(newP - pid.getP()) > 1e-9 || Math.abs(newD - pid.getD()) > 1e-9) {
            pid.setPID(newP, 0.0, newD);
        }
    }

    @Override
    public void periodic() {
        updateInputs();
        updateGainsFromDashboard();

        if (TestModeUtil.isRealTest()) {
            stop();
            return;
        }

        // Tuning mode: dashboard angle overrides supervisor
        if (TuningManager.isTuningMode()) {
            double testDeg = TuningManager.HOOD_TEST_ANGLE_DEG.get();
            if (!Double.isNaN(testDeg)) {
                angleRequestRad = Math.toRadians(testDeg);
            }
            Logger.recordOutput("VariableHood/TuningMode", true);
        } else {
            Logger.recordOutput("VariableHood/TuningMode", false);
        }

        controlToSetpoint(angleRequestRad);

        Logger.recordOutput("VariableHood/GoalRad", angleRequestRad);
        Logger.recordOutput("VariableHood/MeasuredRad", inputs.positionRad);
        Logger.recordOutput("VariableHood/ErrorRad", angleRequestRad - inputs.positionRad);

        if (Math.abs(inputs.positionRad) < Math.toRadians(1.0)) {
            isZeroed = true;
        }
    }
}
