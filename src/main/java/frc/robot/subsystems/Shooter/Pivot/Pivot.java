package frc.robot.subsystems.Shooter.Pivot;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.sim.SimConstants;
import frc.robot.TestModeUtil;
import frc.robot.subsystems.Shooter.ShooterConstants;
import frc.robot.tuning.TuningManager;
import org.littletonrobotics.junction.Logger;

public class Pivot extends SubsystemBase {
    private final PivotIO io;
    private final PivotIOInputsAutoLogged inputs = new PivotIOInputsAutoLogged();

    private final PIDController controller;

    private final SimpleMotorFeedforward feedforward;
    private double goalVelocityFeedforwardRadPerSec = 0.0;

    @SuppressWarnings("unused")
    private final Supplier<Pose2d> poseSupplier;

    private double goalAngleRad = 0.0;
    private boolean goalInitialized = false;

    public Pivot(Supplier<Pose2d> poseSupplier) {
        this(RobotBase.isReal() ? new PivotIOReal() : new PivotIOSim(), poseSupplier);
    }

    public Pivot(PivotIO io, Supplier<Pose2d> poseSupplier) {
        this.io = io;
        this.poseSupplier = poseSupplier;

        boolean isReal = RobotBase.isReal();
        double kP = isReal ? ShooterConstants.Pivot.PIVOT_kP : SimConstants.Tuning.Pivot.PIVOT_kP;
        double kI = isReal ? ShooterConstants.Pivot.PIVOT_kI : SimConstants.Tuning.Pivot.PIVOT_kI;
        double kD = isReal ? ShooterConstants.Pivot.PIVOT_kD : SimConstants.Tuning.Pivot.PIVOT_kD;

        controller = new PIDController(kP, kI, kD);

        double kS = isReal
                ? ShooterConstants.Pivot.PIVOT_FEEDFORWARD_kS
                : SimConstants.Tuning.Pivot.PIVOT_FEEDFORWARD_kS;
        double kV = isReal
                ? ShooterConstants.Pivot.PIVOT_FEEDFORWARD_kV
                : SimConstants.Tuning.Pivot.PIVOT_FEEDFORWARD_kV;
        double kA = isReal
                ? ShooterConstants.Pivot.PIVOT_FEEDFORWARD_kA
                : SimConstants.Tuning.Pivot.PIVOT_FEEDFORWARD_kA;
        feedforward = new SimpleMotorFeedforward(kS, kV, kA);

        // Provide a simulation fallback so the turret visibly moves even with untuned gains.
        if (RobotBase.isSimulation()
                && Math.abs(kP) < 1e-6
                && Math.abs(kI) < 1e-6
                && Math.abs(kD) < 1e-6) {
            controller.setPID(8.0, 0.0, 0.4);
        }

        controller.setTolerance(ShooterConstants.Pivot.PIVOT_POSITION_TOLERANCE_RAD);
        controller.setSetpoint(0.0);
    }

    public void setGoalDegrees(double angleDeg) {
        setGoalRadians(Math.toRadians(angleDeg));
    }

    public void setGoalRadians(double angleRad) {
        setGoalInternal(angleRad, 0.0, inputs.positionRad);
    }

    /** Position goal with explicit velocity feedforward (rad/s). */
    public void setGoalRadians(double angleRad, double velocityFeedforwardRadPerSec) {
        setGoalInternal(angleRad, velocityFeedforwardRadPerSec, goalAngleRad);
    }

    private void setGoalInternal(double angleRad, double velocityFeedforwardRadPerSec, double referenceAngleRad) {
        goalAngleRad = clampToLimits(angleRad, referenceAngleRad);
        goalVelocityFeedforwardRadPerSec = velocityFeedforwardRadPerSec;
        goalInitialized = true;
    }

    /** Set a field-relative goal (world angle), compensating for chassis heading. */
    public void setFieldRelativeGoal(Rotation2d fieldRelativeAngle, Rotation2d robotHeading) {
        Rotation2d turretAngle = fieldRelativeAngle.minus(robotHeading);
        setGoalRadians(turretAngle.getRadians());
    }

    public void resetPositionRadians(double positionRad) {
        goalAngleRad = clampToLimits(positionRad, positionRad);
        controller.reset();
        controller.setSetpoint(goalAngleRad);
        goalInitialized = true;
        io.resetPositionRadians(goalAngleRad);
    }

    public double getMotorPositionRotations() {
        return inputs.motorPositionRotations;
    }

    /**
     * Zero the turret encoder at the current physical position.
     * Call this once during initialization after confirming the turret is at its mechanical zero
     * (forward-facing). The TalonFX integrated encoder is relative, so this defines the origin.
     */
    public void zeroAtCurrentPosition() {
        resetPositionRadians(0.0);
    }

    public boolean atGoal() {
        return controller.atSetpoint();
    }

    public double getAngleRadians() {
        return inputs.positionRad;
    }

    public double getVelocityRadPerSec() {
        return inputs.velocityRadPerSec;
    }

    public void stop() {
        io.stop();
    }

    /** Pull live PID/FF gains from the dashboard and apply them. */
    private void updateGainsFromDashboard() {
        double newP = TuningManager.PIVOT_kP.get();
        double newI = TuningManager.PIVOT_kI.get();
        double newD = TuningManager.PIVOT_kD.get();
        if (Math.abs(newP - controller.getP()) > 1e-9
                || Math.abs(newI - controller.getI()) > 1e-9
                || Math.abs(newD - controller.getD()) > 1e-9) {
            controller.setPID(newP, newI, newD);
        }
    }

    @Override
    public void periodic() {
        updateInputs();
        updateGainsFromDashboard();

        if (TestModeUtil.isRealTest()) {
            io.stop();
            return;
        }

        // Tuning mode: dashboard angle overrides auto-aim
        if (TuningManager.isTuningMode()) {
            double testDeg = TuningManager.PIVOT_TEST_ANGLE_DEG.get();
            if (!Double.isNaN(testDeg)) {
                setGoalDegrees(testDeg);
            }
            Logger.recordOutput("Pivot/TuningMode", true);
        } else {
            Logger.recordOutput("Pivot/TuningMode", false);
        }

        runController();
    }

    private void updateInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("Pivot", inputs);
    }

    private void runController() {
        if (!goalInitialized) {
            goalAngleRad = clampToLimits(inputs.positionRad, inputs.positionRad);
            controller.reset();
            controller.setSetpoint(goalAngleRad);
            goalInitialized = true;
        }

        double pidOutput = controller.calculate(inputs.positionRad, goalAngleRad);
        double ffVolts = feedforward.calculate(goalVelocityFeedforwardRadPerSec);
        double volts = MathUtil.clamp(pidOutput + ffVolts, -12.0, 12.0);

        io.setVoltage(volts);

        Logger.recordOutput("Pivot/GoalRad", goalAngleRad);
        Logger.recordOutput("Pivot/ControllerSetpointRad", controller.getSetpoint());
        Logger.recordOutput("Pivot/PIDPositionErrorRad", goalAngleRad - inputs.positionRad);
        Logger.recordOutput("Pivot/VelocityFeedforwardRadPerSec", goalVelocityFeedforwardRadPerSec);
        Logger.recordOutput("Pivot/AppliedVolts", volts);
    }

    /**
     * Clamp to mechanical limits but choose the nearest reachable wrap to avoid large jumps when the
     * desired angle falls outside the 0-270 degree window.
     */
    private double clampToLimits(double desiredAngleRad, double currentAngleRad) {
        double min = ShooterConstants.Pivot.MIN_ANGLE_RAD;
        double max = ShooterConstants.Pivot.MAX_ANGLE_RAD;
        if (max <= min) {
            return desiredAngleRad;
        }

        double span = max - min;
        double twoPi = 2.0 * Math.PI;

        // Generate candidate wraps that land within the legal window.
        double base = desiredAngleRad;
        // Bring base into [min - 2π, max + 2π] to keep candidate count small
        while (base > max + twoPi) base -= twoPi;
        while (base < min - twoPi) base += twoPi;

        double[] candidates = new double[] {base, base + twoPi, base - twoPi};
        double best = MathUtil.clamp(base, min, max);
        double bestError = Math.abs(best - currentAngleRad);

        for (double cand : candidates) {
            if (cand < min || cand > max) {
                continue;
            }
            double err = Math.abs(cand - currentAngleRad);
            if (err < bestError) {
                bestError = err;
                best = cand;
            }
        }

        return MathUtil.clamp(best, min, max);
    }
}
