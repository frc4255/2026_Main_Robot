package frc.robot.subsystems.Shooter.VariableHood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.TestModeUtil;
import frc.robot.subsystems.Shooter.ShooterConstants;
import frc.robot.tuning.TuningManager;
import org.littletonrobotics.junction.Logger;

/**
 * Variable hood subsystem modeled after the Flywheel structure: PID + feedforward control on hood
 * angle in radians, with sim/real IO abstraction.
 */
public class VariableHood extends SubsystemBase {
    private static final double TWO_PI = 2.0 * Math.PI;

    private static double radiansToRotations(double radians) {
        return radians / TWO_PI;
    }

    private static double rotationsToRadians(double rotations) {
        return rotations * TWO_PI;
    }

    private final VariableHoodIO io;
    private final VariableHoodInputsAutoLogged inputs = new VariableHoodInputsAutoLogged();

    // PID/FF use radians, so no unit conversion helpers needed
    private final PIDController pid;

    private double angleRequestRad = 0.0;
    private double shotModelHoodDeg = Double.NaN;
    private boolean isZeroed = false;

    public VariableHood() {
        this(RobotBase.isReal() ? new VariableHoodIOReal() : new VariableHoodIOSim());
    }

    public VariableHood(VariableHoodIO io) {
        this.io = io;

        // Seed PID with TuningManager defaults (sim-aware via realOrSim).
        double kP = TuningManager.HOOD_kP.get();
        double kD = TuningManager.HOOD_kD.get();

        pid = new PIDController(kP, 0.0, kD);
        pid.setTolerance(Math.toRadians(1.0)); // TODO: tune tolerance (radians)
    }

    public void setAngleDegrees(double angleDeg) {
        angleRequestRad = Math.toRadians(angleDeg);
    }

    public void setAngleRadians(double angleRad) {
        angleRequestRad = angleRad;
    }

    /** Called by RobotState each cycle to provide the ShotModel's calculated hood angle for delta logging. */
    public void setShotModelHoodDeg(double deg) {
        shotModelHoodDeg = deg;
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
        return rotationsToRadians(inputs.positionRotations);
    }

    public void stop() {
        io.stop();
    }

    private void updateInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("VariableHood", inputs);
    }

    /**
     * Compute feedforward voltage from live TuningManager values.
     * Replaces the old immutable SimpleMotorFeedforward.
     */
    private double computeFeedforward(double velocityRadPerSec) {
        double kS = TuningManager.HOOD_kS.get();
        double kV = TuningManager.HOOD_kV.get();
        return kS * Math.signum(velocityRadPerSec) + kV * velocityRadPerSec;
    }

    private double clampTargetRad(double targetRad) {
        double minRad = rotationsToRadians(
                Math.min(
                        ShooterConstants.VariableHood.MIN_ROTATIONS,
                        ShooterConstants.VariableHood.MAX_ROTATIONS));
        double maxRad = rotationsToRadians(
                Math.max(
                        ShooterConstants.VariableHood.MIN_ROTATIONS,
                        ShooterConstants.VariableHood.MAX_ROTATIONS));
        return MathUtil.clamp(targetRad, minRad, maxRad);
    }

    private void controlToSetpoint(double targetRad) {
        double current = rotationsToRadians(inputs.positionRotations);
        double pidVolts = pid.calculate(current, targetRad);
        // Desired velocity is zero (hold angle). If you add motion profiling,
        // pass desired velocity/accel into feedforward instead.
        double ffVolts = computeFeedforward(0.0);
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

        // Tuning mode: dashboard degrees override supervisor
        if (TuningManager.isTuningMode()) {
            double testDeg = TuningManager.HOOD_TEST_ANGLE_DEG.get();
            if (Math.abs(testDeg) < 999.0) {
                angleRequestRad = Math.toRadians(testDeg);
            }
            Logger.recordOutput("VariableHood/TuningMode", true);
            Logger.recordOutput("VariableHood/OverrideDeg", testDeg);
            if (!Double.isNaN(shotModelHoodDeg)) {
                Logger.recordOutput("VariableHood/ShotModelDeg", shotModelHoodDeg);
                if (Math.abs(testDeg) < 999.0) {
                    Logger.recordOutput("VariableHood/DeltaDeg", testDeg - shotModelHoodDeg);
                }
            }
        } else {
            Logger.recordOutput("VariableHood/TuningMode", false);
        }

        double clampedRequestRad = clampTargetRad(angleRequestRad);
        controlToSetpoint(clampedRequestRad);

        double measuredRot = inputs.positionRotations;
        double goalRot = radiansToRotations(clampedRequestRad);
        double errorRot = goalRot - measuredRot;

        Logger.recordOutput("VariableHood/GoalRotations", goalRot);
        Logger.recordOutput("VariableHood/MeasuredRotations", measuredRot);
        Logger.recordOutput("VariableHood/ErrorRotations", errorRot);
        Logger.recordOutput("VariableHood/VelocityRPS", inputs.velocityRotationsPerSec);

        if (Math.abs(rotationsToRadians(inputs.positionRotations)) < Math.toRadians(1.0)) {
            isZeroed = true;
        }
    }
}
