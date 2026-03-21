package frc.robot.subsystems.Shooter.Turret;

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

public class Turret extends SubsystemBase {
    private final TurretIO io;
    private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();

    private final PIDController controller;

    private final SimpleMotorFeedforward feedforward;
    private double goalVelocityFeedforwardRadPerSec = 0.0;

    @SuppressWarnings("unused")
    private final Supplier<Pose2d> poseSupplier;

    private double goalAngleRad = 0.0;
    private boolean goalInitialized = false;

    public Turret(Supplier<Pose2d> poseSupplier) {
        this(RobotBase.isReal() ? new TurretIOReal() : new TurretIOSim(), poseSupplier);
    }

    public Turret(TurretIO io, Supplier<Pose2d> poseSupplier) {
        this.io = io;
        this.poseSupplier = poseSupplier;

        boolean isReal = RobotBase.isReal();
        double kP = isReal ? ShooterConstants.Turret.TURRET_kP : SimConstants.Tuning.Turret.TURRET_kP;
        double kI = isReal ? ShooterConstants.Turret.TURRET_kI : SimConstants.Tuning.Turret.TURRET_kI;
        double kD = isReal ? ShooterConstants.Turret.TURRET_kD : SimConstants.Tuning.Turret.TURRET_kD;

        controller = new PIDController(kP, kI, kD);

        double kS = isReal
                ? ShooterConstants.Turret.TURRET_FEEDFORWARD_kS
                : SimConstants.Tuning.Turret.TURRET_FEEDFORWARD_kS;
        double kV = isReal
                ? ShooterConstants.Turret.TURRET_FEEDFORWARD_kV
                : SimConstants.Tuning.Turret.TURRET_FEEDFORWARD_kV;
        double kA = isReal
                ? ShooterConstants.Turret.TURRET_FEEDFORWARD_kA
                : SimConstants.Tuning.Turret.TURRET_FEEDFORWARD_kA;
        feedforward = new SimpleMotorFeedforward(kS, kV, kA);

        // Provide a simulation fallback so the turret visibly moves even with untuned gains.
        if (RobotBase.isSimulation()
                && Math.abs(kP) < 1e-6
                && Math.abs(kI) < 1e-6
                && Math.abs(kD) < 1e-6) {
            controller.setPID(8.0, 0.0, 0.4);
        }

        controller.setTolerance(ShooterConstants.Turret.TURRET_POSITION_TOLERANCE_RAD);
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
        double newP = TuningManager.TURRET_kP.get();
        double newI = TuningManager.TURRET_kI.get();
        double newD = TuningManager.TURRET_kD.get();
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
            double testDeg = TuningManager.TURRET_TEST_ANGLE_DEG.get();
            if (!Double.isNaN(testDeg)) {
                setGoalDegrees(testDeg);
            }
            Logger.recordOutput("Turret/TuningMode", true);
        } else {
            Logger.recordOutput("Turret/TuningMode", false);
        }

        runController();
    }

    private void updateInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("Turret", inputs);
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

        Logger.recordOutput("Turret/GoalRad", goalAngleRad);
        Logger.recordOutput("Turret/ControllerSetpointRad", controller.getSetpoint());
        Logger.recordOutput("Turret/PIDPositionErrorRad", goalAngleRad - inputs.positionRad);
        Logger.recordOutput("Turret/VelocityFeedforwardRadPerSec", goalVelocityFeedforwardRadPerSec);
        Logger.recordOutput("Turret/AppliedVolts", volts);
    }

    /**
     * Clamp to mechanical limits but choose the nearest reachable wrap to avoid large jumps when the
     * desired angle falls outside the 0-270 degree window.
     */
    private double clampToLimits(double desiredAngleRad, double currentAngleRad) {
        double min = ShooterConstants.Turret.MIN_ANGLE_RAD;
        double max = ShooterConstants.Turret.MAX_ANGLE_RAD;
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
