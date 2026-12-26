package frc.robot.subsystems.Shooter.Turret;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.TestModeUtil;
import frc.robot.subsystems.Shooter.ShooterConstants;
import frc.robot.tuning.TuningManager;
import org.littletonrobotics.junction.Logger;

public class Turret extends SubsystemBase {
    private final TurretIO io;
    private final TurretIOInputsAutoLogged inputs = new TurretIOInputsAutoLogged();

    private final PIDController controller;

    private double goalVelocityFeedforwardRadPerSec = 0.0;

    private final Supplier<Pose2d> poseSupplier;

    private double goalAngleRad = 0.0;
    private boolean goalInitialized = false;
    /** True after the first updateInputs() call — prevents acting on stale default values. */
    private boolean inputsPopulated = false;

    // ── Hybrid profiled controller ──────────────────────────────────────────
    private enum ControlMode { TRACKING, PROFILING }
    private ControlMode controlMode = ControlMode.TRACKING;

    private TrapezoidProfile.Constraints profileConstraints = new TrapezoidProfile.Constraints(
            ShooterConstants.Turret.TURRET_MAX_VELOCITY_RAD_PER_SEC,
            ShooterConstants.Turret.TURRET_MAX_ACCELERATION_RAD_PER_SEC_SQ);
    private TrapezoidProfile profile = new TrapezoidProfile(profileConstraints);

    /** Theoretical profile state (position + velocity) advanced each loop during PROFILING. */
    private TrapezoidProfile.State profileCurrent = new TrapezoidProfile.State(0.0, 0.0);
    /** The profile endpoint committed when PROFILING began; used for deadband filtering. */
    private double committedGoalRad = 0.0;
    /** True when the current profiled move is a wrap-around (>180°). Uses larger deadband. */
    private boolean wrapping = false;

    private double lastTimestampSec = Timer.getFPGATimestamp();

    public Turret(Supplier<Pose2d> poseSupplier) {
        this(RobotBase.isReal() ? new TurretIOReal() : new TurretIOSim(), poseSupplier);
    }

    public Turret(TurretIO io, Supplier<Pose2d> poseSupplier) {
        this.io = io;
        this.poseSupplier = poseSupplier;

        // Seed PID with TuningManager defaults (sim-aware via realOrSim).
        // updateGainsFromDashboard() keeps these in sync every loop.
        double kP = TuningManager.TURRET_kP.get();
        double kI = TuningManager.TURRET_kI.get();
        double kD = TuningManager.TURRET_kD.get();

        controller = new PIDController(kP, kI, kD);

        controller.setTolerance(ShooterConstants.Turret.TURRET_POSITION_TOLERANCE_RAD);
        controller.setSetpoint(0.0);
    }

    public void setGoalDegrees(double angleDeg) {
        setGoalRadians(Math.toRadians(angleDeg));
    }

    public void setGoalRadians(double angleRad) {
        if (!inputsPopulated) return; // Defer until we have real sensor data
        setGoalInternal(angleRad, 0.0, inputs.positionRad, false);
    }

    /**
     * Position goal with explicit velocity feedforward (rad/s).
     * Called from AutoAimTurret — the angle is already unwrapped by calculateTurretControl,
     * so we skip the k×2π re-search in clampToLimits and just hard-clamp.
     */
    public void setGoalRadians(double angleRad, double velocityFeedforwardRadPerSec) {
        if (!inputsPopulated) return; // Defer until we have real sensor data
        setGoalInternal(angleRad, velocityFeedforwardRadPerSec, goalAngleRad, true);
    }

    /**
     * @param preUnwrapped true when the caller already performed k×2π unwrapping
     *                     (e.g. calculateTurretControl). Skips clampToLimits' own
     *                     candidate search and uses a simple MathUtil.clamp instead.
     */
    private void setGoalInternal(double angleRad, double velocityFeedforwardRadPerSec,
                                 double referenceAngleRad, boolean preUnwrapped) {
        double clamped = preUnwrapped
                ? MathUtil.clamp(angleRad,
                        ShooterConstants.Turret.MIN_ANGLE_RAD,
                        ShooterConstants.Turret.MAX_ANGLE_RAD)
                : clampToLimits(angleRad, referenceAngleRad);
        goalVelocityFeedforwardRadPerSec = velocityFeedforwardRadPerSec;
        goalInitialized = true;

        if (controlMode == ControlMode.PROFILING) {
            // During a wrap, don't abandon the committed goal for one on the opposite side.
            // calculateTurretControl may transiently pick the near-side candidate while
            // the turret is mid-slew; accepting it would cause oscillation.
            if (wrapping && Math.abs(clamped - committedGoalRad) > Math.PI) {
                return;
            }
            double deadband = wrapping
                    ? ShooterConstants.Turret.WRAP_GOAL_DEADBAND_RAD
                    : ShooterConstants.Turret.PROFILE_GOAL_DEADBAND_RAD;
            if (Math.abs(clamped - committedGoalRad) < deadband) {
                // Small perturbation during profiling — ignore to avoid re-planning every loop.
                return;
            }
            // Goal has moved outside the deadband; update the committed endpoint.
            // TrapezoidProfile.calculate() will adapt smoothly from the current profile state.
            committedGoalRad = clamped;
            goalAngleRad = clamped;
            return;
        }

        // TRACKING mode: check if the requested move is large enough to require profiling.
        if (Math.abs(clamped - inputs.positionRad) > ShooterConstants.Turret.PROFILE_THRESHOLD_RAD) {
            controlMode = ControlMode.PROFILING;
            profileCurrent = new TrapezoidProfile.State(inputs.positionRad, inputs.velocityRadPerSec);
            committedGoalRad = clamped;
            wrapping = Math.abs(clamped - inputs.positionRad) > Math.PI; // > 180° = wrap
        }

        goalAngleRad = clamped;
    }

    /** Set a field-relative goal (world angle), compensating for chassis heading. */
    public void setFieldRelativeGoal(Rotation2d fieldRelativeAngle, Rotation2d robotHeading) {
        Rotation2d turretAngle = fieldRelativeAngle.minus(robotHeading);
        setGoalRadians(turretAngle.getRadians());
    }

    public void resetPositionRadians(double positionRad) {
        goalAngleRad = clampToLimits(positionRad, positionRad);
        committedGoalRad = goalAngleRad;
        profileCurrent = new TrapezoidProfile.State(goalAngleRad, 0.0);
        controlMode = ControlMode.TRACKING;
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
        // Still executing a large-angle profile — not safe to shoot yet.
        if (controlMode == ControlMode.PROFILING) return false;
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

    /** Pull live PID gains and profile constraints from the dashboard and apply them. */
    private void updateGainsFromDashboard() {
        double newP = TuningManager.TURRET_kP.get();
        double newI = TuningManager.TURRET_kI.get();
        double newD = TuningManager.TURRET_kD.get();
        if (Math.abs(newP - controller.getP()) > 1e-9
                || Math.abs(newI - controller.getI()) > 1e-9
                || Math.abs(newD - controller.getD()) > 1e-9) {
            controller.setPID(newP, newI, newD);
        }

        double newMaxVelocity =
                Math.max(1e-4, TuningManager.TURRET_PROFILE_MAX_VELOCITY_RAD_PER_SEC.get());
        double newMaxAcceleration =
                Math.max(1e-4, TuningManager.TURRET_PROFILE_MAX_ACCELERATION_RAD_PER_SEC_SQ.get());
        if (Math.abs(newMaxVelocity - profileConstraints.maxVelocity) > 1e-9
                || Math.abs(newMaxAcceleration - profileConstraints.maxAcceleration) > 1e-9) {
            profileConstraints = new TrapezoidProfile.Constraints(newMaxVelocity, newMaxAcceleration);
            profile = new TrapezoidProfile(profileConstraints);
        }
    }

    /**
     * Compute feedforward voltage from live TuningManager values.
     * Replaces the old immutable SimpleMotorFeedforward.
     */
    private double computeFeedforward(double velocityRadPerSec) {
        double kS = TuningManager.TURRET_kS.get();
        double kV = TuningManager.TURRET_kV.get();
        return kS * Math.signum(velocityRadPerSec) + kV * velocityRadPerSec;
    }

    @Override
    public void periodic() {
        updateInputs();
        updateGainsFromDashboard();

        if (TestModeUtil.isRealTest()) {
            io.stop();
            return;
        }

        // Tuning mode: dashboard angle overrides auto-aim.
        // Priority: field-relative angle > robot-relative angle > auto-aim.
        if (TuningManager.isTuningMode()) {
            double fieldDeg = TuningManager.TURRET_TEST_FIELD_ANGLE_DEG.get();
            double robotDeg = TuningManager.TURRET_TEST_ANGLE_DEG.get();

            if (isValidTestAngle(fieldDeg)) {
                // Convert field-relative goal to robot-relative using current heading.
                Rotation2d robotHeading = poseSupplier.get().getRotation();
                Rotation2d robotRelative = Rotation2d.fromDegrees(fieldDeg).relativeTo(robotHeading);
                setGoalRadians(robotRelative.getRadians());
                Logger.recordOutput("Turret/TuningAngleSource", "FIELD");
            } else if (isValidTestAngle(robotDeg)) {
                setGoalDegrees(robotDeg);
                Logger.recordOutput("Turret/TuningAngleSource", "ROBOT");
            } else {
                Logger.recordOutput("Turret/TuningAngleSource", "AUTO_AIM");
            }
            Logger.recordOutput("Turret/TuningMode", true);
        } else {
            Logger.recordOutput("Turret/TuningMode", false);
            Logger.recordOutput("Turret/TuningAngleSource", "NONE");
        }

        runController();
    }

    private void updateInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("Turret", inputs);
        inputsPopulated = true;
    }

    /** Returns true if a dashboard test angle is within a valid range (not the 9999 sentinel). */
    private static boolean isValidTestAngle(double deg) {
        return Math.abs(deg) <= 360.0;
    }

    private void runController() {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestampSec;
        if (dt <= 0.0 || dt > 0.1) dt = 0.02;
        lastTimestampSec = now;

        if (!goalInitialized) {
            goalAngleRad = clampToLimits(inputs.positionRad, inputs.positionRad);
            profileCurrent = new TrapezoidProfile.State(inputs.positionRad, 0.0);
            committedGoalRad = goalAngleRad;
            controller.reset();
            goalInitialized = true;
            controlMode = ControlMode.TRACKING;
        }

        double pidTarget;
        double ffVelocityRadPerSec;

        if (controlMode == ControlMode.PROFILING) {
            // Advance the theoretical profile state by dt toward the committed goal.
            TrapezoidProfile.State goalState = new TrapezoidProfile.State(committedGoalRad, 0.0);
            profileCurrent = profile.calculate(dt, profileCurrent, goalState);

            pidTarget = profileCurrent.position;
            ffVelocityRadPerSec = profileCurrent.velocity; // kS/kV based on profile velocity

            // Switch back to pure PID once the profile has converged to the goal.
            boolean profileDone =
                    Math.abs(profileCurrent.position - committedGoalRad)
                            < ShooterConstants.Turret.TURRET_POSITION_TOLERANCE_RAD
                    && Math.abs(profileCurrent.velocity) < 0.05; // rad/s threshold
            if (profileDone) {
                controlMode = ControlMode.TRACKING;
                wrapping = false;
                goalAngleRad = committedGoalRad;
                controller.reset();
            }
        } else {
            // TRACKING: pure PID with auto-aim velocity feedforward.
            pidTarget = goalAngleRad;
            ffVelocityRadPerSec = goalVelocityFeedforwardRadPerSec;
        }

        double pidOutput = controller.calculate(inputs.positionRad, pidTarget);
        double ffVolts = computeFeedforward(ffVelocityRadPerSec);
        double volts = MathUtil.clamp(pidOutput + ffVolts, -12.0, 12.0);

        io.setVoltage(volts);

        Logger.recordOutput("Turret/ControlMode", controlMode.toString());
        Logger.recordOutput("Turret/Wrapping", wrapping);
        Logger.recordOutput("Turret/GoalRad", goalAngleRad);
        Logger.recordOutput("Turret/CommittedGoalRad", committedGoalRad);
        Logger.recordOutput("Turret/ProfileMaxVelocityRadPerSec", profileConstraints.maxVelocity);
        Logger.recordOutput("Turret/ProfileMaxAccelerationRadPerSecSq", profileConstraints.maxAcceleration);
        Logger.recordOutput("Turret/ProfilePositionRad", profileCurrent.position);
        Logger.recordOutput("Turret/ProfileVelocityRadPerSec", profileCurrent.velocity);
        Logger.recordOutput("Turret/PIDTargetRad", pidTarget);
        Logger.recordOutput("Turret/PIDPositionErrorRad", pidTarget - inputs.positionRad);
        Logger.recordOutput("Turret/VelocityFeedforwardRadPerSec", ffVelocityRadPerSec);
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
