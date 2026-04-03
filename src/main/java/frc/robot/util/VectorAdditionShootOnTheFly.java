package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants;

/**
 * Shoot-on-the-fly compensation using vector addition.
 *
 * <p>The solver keeps shooter pitch fixed (hood angle) and solves for:
 * <ul>
 *   <li>field yaw to target while canceling lateral chassis velocity, and</li>
 *   <li>required shooter muzzle speed so the resulting field-frame ball speed
 *       matches the desired value.</li>
 * </ul>
 */
public class VectorAdditionShootOnTheFly {
    private static final double EPSILON = 1e-6;
    private static final double ROOT_RESIDUAL_TOLERANCE_MPS = 1e-6;
    private static final double NEWTON_INITIAL_GUESS_MPS = 2.0;
    private static final Limits DEFAULT_LIMITS = new Limits(
            0.1,
            60.0,
            -Math.toRadians(89.0),
            Math.toRadians(89.0));

    public enum SolveStatus {
        SOLVED,
        CLAMPED_TO_LIMITS,
        ADJUSTED_FOR_INFEASIBLE_TARGET,
        INFEASIBLE,
        INVALID_INPUT
    }

    /** Inputs using the robot code's public units. {@code robotSpeedMps} is a non-negative magnitude. */
    public record Inputs(
            double robotSpeedMps,
            double robotVelocityAngleRad,
            double desiredResultantRpm,
            double shooterPitchRad,
            double targetAngleRad) {}

    /** Safety limits to prevent pathological speed/angle outputs. */
    public record Limits(
            double minShooterSpeedMps,
            double maxShooterSpeedMps,
            double minYawCompensationRad,
            double maxYawCompensationRad) {
        public Limits {
            if (!Double.isFinite(minShooterSpeedMps)
                    || !Double.isFinite(maxShooterSpeedMps)
                    || !Double.isFinite(minYawCompensationRad)
                    || !Double.isFinite(maxYawCompensationRad)) {
                throw new IllegalArgumentException("All limits must be finite");
            }
            if (minShooterSpeedMps < 0.0 || maxShooterSpeedMps < minShooterSpeedMps) {
                throw new IllegalArgumentException("Invalid shooter speed limits");
            }
            if (maxYawCompensationRad < minYawCompensationRad) {
                throw new IllegalArgumentException("Invalid yaw compensation limits");
            }
        }
    }

    /** Solved shoot-on-the-fly compensation output. */
    public record Solution(
            SolveStatus status,
            Rotation2d shooterYawField,
            double shooterRpm,
            double resultantSpeedMps,
            double resultantForwardSpeedMps,
            double resultantVerticalSpeedMps,
            double resultantPerpendicularErrorMps,
            double yawCompensationRad) {
        public boolean solved() {
            return status == SolveStatus.SOLVED
                    || status == SolveStatus.CLAMPED_TO_LIMITS
                    || status == SolveStatus.ADJUSTED_FOR_INFEASIBLE_TARGET;
        }
    }

    private record Eval(
            double shooterSpeedMps,
            double shooterYawRad,
            double resultantSpeedMps,
            double resultantForwardSpeedMps,
            double resultantVerticalSpeedMps,
            double resultantPerpendicularErrorMps,
            boolean yawClamped) {}

    private final double wheelDiameterMeters;
    private final Limits limits;

    public VectorAdditionShootOnTheFly() {
        this(Constants.ShotParameters.FLYWHEEL_WHEEL_DIAMETER_METERS, DEFAULT_LIMITS);
    }

    public VectorAdditionShootOnTheFly(double wheelDiameterMeters) {
        this(wheelDiameterMeters, DEFAULT_LIMITS);
    }

    public VectorAdditionShootOnTheFly(Limits limits) {
        this(Constants.ShotParameters.FLYWHEEL_WHEEL_DIAMETER_METERS, limits);
    }

    public VectorAdditionShootOnTheFly(double wheelDiameterMeters, Limits limits) {
        if (wheelDiameterMeters <= 0.0) {
            throw new IllegalArgumentException("wheelDiameterMeters must be > 0");
        }
        this.wheelDiameterMeters = wheelDiameterMeters;
        this.limits = limits;
    }

    /** Convert flywheel RPM to ball speed at the shooter exit (m/s). */
    public double rpmToBallSpeed(double rpm) {
        return rpm * Math.PI * wheelDiameterMeters / 60.0;
    }

    /** Convert ball speed at the shooter exit (m/s) to flywheel RPM. */
    public double ballSpeedToRpm(double speedMps) {
        return speedMps / (Math.PI * wheelDiameterMeters) * 60.0;
    }

    /**
     * Solve using direct Desmos-style inputs.
     *
     * <p>The requested resultant speed is provided as flywheel RPM so callers can stay in the
     * same units as the rest of the shooter code. This method converts to ball-speed m/s
     * internally before solving.
     */
    public Solution solve(Inputs inputs) {
        if (!isFinite(inputs.robotSpeedMps())
                || !isFinite(inputs.robotVelocityAngleRad())
                || !isFinite(inputs.desiredResultantRpm())
                || !isFinite(inputs.shooterPitchRad())
                || !isFinite(inputs.targetAngleRad())
                || inputs.robotSpeedMps() < 0.0
                || inputs.desiredResultantRpm() <= EPSILON) {
            double safeTargetAngle = isFinite(inputs.targetAngleRad()) ? inputs.targetAngleRad() : 0.0;
            return invalidSolution(safeTargetAngle);
        }

        double cosPitch = Math.cos(inputs.shooterPitchRad());
        if (cosPitch <= EPSILON) {
            return invalidSolution(inputs.targetAngleRad());
        }

        double speed = inputs.robotSpeedMps();
        double robotVx = speed * Math.cos(inputs.robotVelocityAngleRad());
        double robotVy = speed * Math.sin(inputs.robotVelocityAngleRad());
        double desiredResultantSpeedMps = rpmToBallSpeed(inputs.desiredResultantRpm());

        return solveFromComponents(
                robotVx,
                robotVy,
                inputs.targetAngleRad(),
                inputs.shooterPitchRad(),
                desiredResultantSpeedMps,
                true,
                false);
    }

    /** Convenience overload using pose + target and a desired field-relative speed expressed as RPM. */
    public Solution solve(
            Pose2d robotPose,
            ChassisSpeeds fieldRelativeSpeeds,
            Translation2d targetPosition,
            double shooterPitchRad,
            double desiredResultantRpm) {
        Translation2d toTarget = targetPosition.minus(robotPose.getTranslation());
        double targetAngleRad = Math.atan2(toTarget.getY(), toTarget.getX());
        return solve(fieldRelativeSpeeds, Rotation2d.fromRadians(targetAngleRad), shooterPitchRad, desiredResultantRpm);
    }

    /** Convenience overload using field-relative chassis speeds and a target yaw. */
    public Solution solve(
            ChassisSpeeds fieldRelativeSpeeds,
            Rotation2d targetAngleField,
            double shooterPitchRad,
            double desiredResultantRpm) {
        return solveFromComponents(
                fieldRelativeSpeeds.vxMetersPerSecond,
                fieldRelativeSpeeds.vyMetersPerSecond,
                targetAngleField.getRadians(),
                shooterPitchRad,
                rpmToBallSpeed(desiredResultantRpm),
                true,
                false);
    }

    private Solution solveFromComponents(
            double robotVx,
            double robotVy,
            double targetAngleRad,
            double shooterPitchRad,
            double desiredResultantSpeedMps) {
        return solveFromComponents(
                robotVx,
                robotVy,
                targetAngleRad,
                shooterPitchRad,
                desiredResultantSpeedMps,
                true,
                false);
    }

    private Solution solveFromComponents(
            double robotVx,
            double robotVy,
            double targetAngleRad,
            double shooterPitchRad,
            double desiredResultantSpeedMps,
            boolean allowInfeasibleAdjustment,
            boolean adjustedForInfeasibleTarget) {
        if (!isFinite(robotVx)
                || !isFinite(robotVy)
                || !isFinite(targetAngleRad)
                || !isFinite(shooterPitchRad)
                || !isFinite(desiredResultantSpeedMps)
                || desiredResultantSpeedMps <= EPSILON) {
            return invalidSolution(isFinite(targetAngleRad) ? targetAngleRad : 0.0);
        }

        double cosPitch = Math.cos(shooterPitchRad);
        if (cosPitch <= EPSILON) {
            return invalidSolution(targetAngleRad);
        }

        double ux = Math.cos(targetAngleRad);
        double uy = Math.sin(targetAngleRad);
        double perpX = -uy;
        double perpY = ux;

        double robotParallel = robotVx * ux + robotVy * uy;
        double robotPerpendicular = robotVx * perpX + robotVy * perpY;

        // Closed-form quadratic solve for x = v_s^2.
        // Squaring introduces an extra candidate root, so we evaluate both
        // positive-speed branches against the original (unsquared) equation.
        // Derivation:
        // (v_r^2 - p^2 + q^2 - x)^2 = 4 p^2 (cos^2(theta_v) * x - q^2)
        // where p = robotParallel, q = robotPerpendicular.
        double p2 = robotParallel * robotParallel;
        double q2 = robotPerpendicular * robotPerpendicular;
        double vr2 = desiredResultantSpeedMps * desiredResultantSpeedMps;
        double cos2 = cosPitch * cosPitch;
        double aTerm = vr2 - p2 + q2;
        double bTerm = aTerm + 2.0 * p2 * cos2;
        double discriminant = bTerm * bTerm - (aTerm * aTerm + 4.0 * p2 * q2);

        boolean clamped = false;
        if (discriminant < 0.0) {
            discriminant = 0.0;
            clamped = true;
        }

        double sqrtDiscriminant = Math.sqrt(discriminant);
        double xPlus = bTerm + sqrtDiscriminant;
        double xMinus = bTerm - sqrtDiscriminant;

        double rawPlus = xPlus >= 0.0 ? Math.sqrt(xPlus) : Double.NaN;
        double rawMinus = xMinus >= 0.0 ? Math.sqrt(xMinus) : Double.NaN;

        double rawShooterSpeed = selectPhysicalPositiveSpeed(
                rawPlus,
                rawMinus,
                robotVx,
                robotVy,
                targetAngleRad,
                shooterPitchRad,
                desiredResultantSpeedMps,
                robotPerpendicular);

        if (!isFinite(rawShooterSpeed)) {
            if (allowInfeasibleAdjustment && Constants.ShotParameters.VECTOR_ADDITION_ADJUST_INFEASIBLE_TARGETS) {
                double adjustedResultantSpeedMps = computeAdjustedInfeasibleResultantSpeed(
                        desiredResultantSpeedMps,
                        robotParallel,
                        robotPerpendicular,
                        shooterPitchRad);
                if (isFinite(adjustedResultantSpeedMps) && adjustedResultantSpeedMps > desiredResultantSpeedMps + EPSILON) {
                    return solveFromComponents(
                            robotVx,
                            robotVy,
                            targetAngleRad,
                            shooterPitchRad,
                            adjustedResultantSpeedMps,
                            false,
                            true);
                }
            }
            return infeasibleSolution(targetAngleRad);
        }

        // Enforce minimum physically-feasible speed to cancel lateral velocity.
        double minFeasibleSpeed = Math.abs(robotPerpendicular) / cosPitch + EPSILON;
        double minSpeed = Math.max(minFeasibleSpeed, limits.minShooterSpeedMps());
        double maxSpeed = Math.max(minSpeed, limits.maxShooterSpeedMps());
        double shooterSpeed = MathUtil.clamp(rawShooterSpeed, minSpeed, maxSpeed);
        if (Math.abs(shooterSpeed - rawShooterSpeed) > 1e-9) {
            clamped = true;
        }

        Eval eval = evaluate(
                shooterSpeed,
                robotVx,
                robotVy,
                targetAngleRad,
                shooterPitchRad,
                ux,
                uy,
                perpX,
                perpY,
                robotPerpendicular,
                limits.minYawCompensationRad(),
                limits.maxYawCompensationRad());

        if (eval.yawClamped()) {
            clamped = true;
        }

        SolveStatus status = adjustedForInfeasibleTarget
                ? SolveStatus.ADJUSTED_FOR_INFEASIBLE_TARGET
                : clamped ? SolveStatus.CLAMPED_TO_LIMITS : SolveStatus.SOLVED;
        return toSolution(status, eval, targetAngleRad);
    }

    private static double selectPhysicalPositiveSpeed(
            double plusCandidateMps,
            double minusCandidateMps,
            double robotVx,
            double robotVy,
            double targetAngleRad,
            double shooterPitchRad,
            double desiredResultantSpeedMps,
            double robotPerpendicular) {
        double plusResidual = originalEquationResidual(
                plusCandidateMps,
                robotVx,
                robotVy,
                targetAngleRad,
                shooterPitchRad,
                desiredResultantSpeedMps,
                robotPerpendicular);
        double minusResidual = originalEquationResidual(
                minusCandidateMps,
                robotVx,
                robotVy,
                targetAngleRad,
                shooterPitchRad,
                desiredResultantSpeedMps,
                robotPerpendicular);

        boolean plusValid = isResidualMatch(plusCandidateMps, plusResidual);
        boolean minusValid = isResidualMatch(minusCandidateMps, minusResidual);
        if (plusValid && minusValid) {
            if (minusResidual < plusResidual - 1e-9) {
                return minusCandidateMps;
            }
            if (plusResidual < minusResidual - 1e-9) {
                return plusCandidateMps;
            }
            // Tie-break toward the same basin as the Desmos Newton seed a(1)=2.
            double plusSeedError = Math.abs(plusCandidateMps - NEWTON_INITIAL_GUESS_MPS);
            double minusSeedError = Math.abs(minusCandidateMps - NEWTON_INITIAL_GUESS_MPS);
            return minusSeedError < plusSeedError ? minusCandidateMps : plusCandidateMps;
        }
        if (plusValid) {
            return plusCandidateMps;
        }
        if (minusValid) {
            return minusCandidateMps;
        }
        return Double.NaN;
    }

    private static double originalEquationResidual(
            double shooterSpeedMps,
            double robotVx,
            double robotVy,
            double targetAngleRad,
            double shooterPitchRad,
            double desiredResultantSpeedMps,
            double robotPerpendicular) {
        if (!isFinite(shooterSpeedMps) || shooterSpeedMps <= EPSILON) {
            return Double.NaN;
        }

        double cosPitch = Math.cos(shooterPitchRad);
        double horizontal = shooterSpeedMps * cosPitch;
        if (Math.abs(horizontal) <= EPSILON) {
            return Double.NaN;
        }

        double asinArg = robotPerpendicular / horizontal;
        if (asinArg < -1.0 || asinArg > 1.0) {
            return Double.NaN;
        }

        double shooterYaw = targetAngleRad - Math.asin(asinArg);
        double shooterVx = horizontal * Math.cos(shooterYaw);
        double shooterVy = horizontal * Math.sin(shooterYaw);
        double shooterVz = shooterSpeedMps * Math.sin(shooterPitchRad);

        double resultVx = robotVx + shooterVx;
        double resultVy = robotVy + shooterVy;
        double resultantSpeed = Math.sqrt(resultVx * resultVx + resultVy * resultVy + shooterVz * shooterVz);
        return Math.abs(resultantSpeed - desiredResultantSpeedMps);
    }

    private static boolean isResidualMatch(double shooterSpeedMps, double residualMps) {
        return isFinite(shooterSpeedMps)
                && isFinite(residualMps)
                && residualMps <= ROOT_RESIDUAL_TOLERANCE_MPS;
    }

    private double computeAdjustedInfeasibleResultantSpeed(
            double desiredResultantSpeedMps,
            double robotParallel,
            double robotPerpendicular,
            double shooterPitchRad) {
        double minimumAchievableSpeedMps = computeMinimumAchievableResultantSpeed(
                robotParallel,
                robotPerpendicular,
                shooterPitchRad);
        double bufferMps = rpmToBallSpeed(Constants.ShotParameters.VECTOR_ADDITION_INFEASIBLE_TARGET_BUFFER_RPM);
        return Math.max(desiredResultantSpeedMps, minimumAchievableSpeedMps + bufferMps);
    }

    private double computeMinimumAchievableResultantSpeed(
            double robotParallel,
            double robotPerpendicular,
            double shooterPitchRad) {
        double cosPitch = Math.cos(shooterPitchRad);
        double sinPitch = Math.sin(shooterPitchRad);
        double perpendicularMagnitude = Math.abs(robotPerpendicular);
        double minShooterSpeed = Math.max(
                perpendicularMagnitude / cosPitch + EPSILON,
                limits.minShooterSpeedMps());
        double minHorizontalAtLowerBound = Math.sqrt(Math.max(
                0.0,
                minShooterSpeed * minShooterSpeed * cosPitch * cosPitch
                        - perpendicularMagnitude * perpendicularMagnitude));
        double optimalHorizontalSpeed = Math.max(minHorizontalAtLowerBound, -robotParallel * cosPitch * cosPitch);
        double shooterSpeedAtMinimum = Math.sqrt(
                optimalHorizontalSpeed * optimalHorizontalSpeed
                        + perpendicularMagnitude * perpendicularMagnitude) / cosPitch;
        double resultantForward = robotParallel + optimalHorizontalSpeed;
        double resultantVertical = shooterSpeedAtMinimum * sinPitch;
        return Math.hypot(resultantForward, resultantVertical);
    }

    private static Eval evaluate(
            double shooterSpeedMps,
            double robotVx,
            double robotVy,
            double targetAngleRad,
            double shooterPitchRad,
            double ux,
            double uy,
            double perpX,
            double perpY,
            double robotPerpendicular,
            double minYawCompensationRad,
            double maxYawCompensationRad) {
        double cosPitch = Math.cos(shooterPitchRad);
        double sinPitch = Math.sin(shooterPitchRad);
        double shooterHorizontal = shooterSpeedMps * cosPitch;
        double horizontalSafe = Math.max(shooterHorizontal, EPSILON);

        // Desmos yaw compensation:
        // theta_h = theta_r - asin(v_perp / (v_s * cos(theta_v)))
        double asinArg = MathUtil.clamp(robotPerpendicular / horizontalSafe, -1.0, 1.0);
        double rawYawComp = -Math.asin(asinArg);
        double clampedYawComp = MathUtil.clamp(rawYawComp, minYawCompensationRad, maxYawCompensationRad);
        boolean yawClamped = Math.abs(clampedYawComp - rawYawComp) > 1e-9;
        double shooterYawRad = MathUtil.angleModulus(targetAngleRad + clampedYawComp);

        double shooterVx = shooterHorizontal * Math.cos(shooterYawRad);
        double shooterVy = shooterHorizontal * Math.sin(shooterYawRad);
        double shooterVz = shooterSpeedMps * sinPitch;

        double resultVx = robotVx + shooterVx;
        double resultVy = robotVy + shooterVy;

        double resultantForward = resultVx * ux + resultVy * uy;
        double resultantPerp = resultVx * perpX + resultVy * perpY;
        double resultantSpeed = Math.sqrt(resultVx * resultVx + resultVy * resultVy + shooterVz * shooterVz);

        return new Eval(
                shooterSpeedMps,
                shooterYawRad,
                resultantSpeed,
                resultantForward,
                shooterVz,
                resultantPerp,
                yawClamped);
    }

    private Solution toSolution(SolveStatus status, Eval eval, double targetAngleRad) {
        double yawCompensation = MathUtil.angleModulus(eval.shooterYawRad() - targetAngleRad);
        return new Solution(
                status,
                Rotation2d.fromRadians(eval.shooterYawRad()),
                ballSpeedToRpm(eval.shooterSpeedMps()),
                eval.resultantSpeedMps(),
                eval.resultantForwardSpeedMps(),
                eval.resultantVerticalSpeedMps(),
                eval.resultantPerpendicularErrorMps(),
                yawCompensation);
    }

    private static Solution invalidSolution(double targetAngleRad) {
        return new Solution(
                SolveStatus.INVALID_INPUT,
                Rotation2d.fromRadians(MathUtil.angleModulus(targetAngleRad)),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0);
    }

    private static Solution infeasibleSolution(double targetAngleRad) {
        return new Solution(
                SolveStatus.INFEASIBLE,
                Rotation2d.fromRadians(MathUtil.angleModulus(targetAngleRad)),
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0);
    }

    private static boolean isFinite(double value) {
        return Double.isFinite(value);
    }
}
